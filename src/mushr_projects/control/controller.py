"""Tracking adapters for the upstream successive-linearization QP and Pure Pursuit."""
from copy import deepcopy
from dataclasses import dataclass
from time import perf_counter

import cvxpy as cp
import numpy as np

from .._vendor.mpc_python.optimization import MPC
from .reference import (CONFIG, MAX_ACCEL, MAX_SPEED, MAX_STEER, MAX_STEER_RATE,
                        WHEELBASE, Reference, wrap)


@dataclass
class Command:
    accel: float
    steer: float
    prediction: np.ndarray
    solve_time: float
    status: str
    index: int


class Controller:
    def __init__(self, kind="mpc", dt=0.1):
        if kind not in {"mpc", "pure_pursuit"} or not 0 < dt <= 0.3:
            raise ValueError("Unsupported tracking method or timestep")
        self.kind, self.dt = kind, dt
        self.config = deepcopy(CONFIG)
        self.config["model"]["vehicle"].update(
            width=0.30, max_speed=MAX_SPEED, max_acc=MAX_ACCEL, max_d_acc=4.0,
            max_steer=MAX_STEER, max_d_steer=MAX_STEER_RATE)
        self.steps = max(4, round(1.0 / dt))
        self.config["controller"]["prediction"].update(
            horizon_time=(self.steps + 1e-8)*dt, timestep=dt)
        self.config["controller"]["weights"].update(
            state_cost=[12, 85, 35, 15], final_state_cost=[35, 110, 60, 28],
            input_cost=[1.2, 1.5], input_rate_cost=[1.4, 2])
        self.mpc = MPC(self.config) if kind == "mpc" else None
        self.reset()

    def reset(self):
        self.last = np.zeros(2)
        self.reference = None
        self.index = 0
        if self.mpc is not None:
            self.mpc._previous_trajectory = None
            self.mpc._previous_command = None

    def _solve(self, state, target, inject_solver_failure):
        try:
            if inject_solver_failure:
                raise cp.SolverError("Injected one-shot MPC solver failure")
            prediction, controls = self.mpc.solve(state, target, max_iter=3)
            if prediction is None or not np.isfinite(controls).all() or not np.isfinite(prediction).all():
                raise cp.SolverError("Nonfinite or missing MPC solution")
            return controls[:, 0], prediction.T, "ok"
        except cp.SolverError:
            # Preserve signed velocity; a fresh brake request replaces any stale command.
            self.mpc._previous_trajectory = None
            return np.array([-state[2]/self.dt, 0.0]), self._empty_prediction(), "failed"

    def _empty_prediction(self):
        return np.full((self.steps + 1, 4), np.nan)

    def _pursuit(self, x, ref):
        # Rear-axle lookahead and proportional speed feedback follow PythonRobotics.
        lookahead = 0.38 + 0.25 * abs(x[2])
        goal = min(len(ref.s) - 1, np.searchsorted(ref.s, ref.s[self.index] + lookahead))
        dx, dy = ref.xy[goal] - x[:2]
        lateral = -np.sin(x[3])*dx + np.cos(x[3])*dy
        steer = np.arctan2(2*WHEELBASE*lateral, max(dx*dx + dy*dy, 0.12**2))
        vref = ref.speed[self.index]
        if self.index == len(ref.s) - 1:
            # Correct small longitudinal overshoot as the physical plant settles.
            remaining = np.dot(ref.xy[-1] - x[:2], [np.cos(ref.yaw[-1]), np.sin(ref.yaw[-1])])
            vref = np.clip(1.2 * remaining, -0.18, 0.18)
            steer = 0.0
        return np.array([3.5 * (vref - x[2]), steer])

    def step(self, state, reference: Reference, *, inject_solver_failure=False):
        if inject_solver_failure and self.mpc is None:
            raise ValueError("Solver failure injection requires MPC")
        state = np.array(state, dtype=float, copy=True)
        if state.shape != (4,) or not np.isfinite(state).all():
            raise ValueError("Expected finite rear_x, rear_y, signed speed, yaw")
        if reference is not self.reference:
            self.reference = reference
            self.index = 0
            if self.mpc is not None:
                self.mpc._previous_trajectory = None
        self.index = reference.nearest(state, self.index)
        target = reference.horizon(self.index, self.steps, self.dt)
        # Keep all receding horizons in one world frame, including at +/-pi crossings.
        state[3] = target[3, 0] + wrap(state[3] - target[3, 0])
        elapsed = 0.0
        if self.mpc is None:
            request = self._pursuit(state, reference)
            prediction, status = self._empty_prediction(), "classical"
        else:
            start = perf_counter()
            request, prediction, status = self._solve(state, target, inject_solver_failure)
            elapsed = perf_counter() - start
        limit = np.array([MAX_ACCEL, MAX_STEER])
        change = self.dt * np.array([4.0, MAX_STEER_RATE])
        request = np.clip(request, -limit, limit)
        command = np.clip(request, self.last - change, self.last + change)
        if status == "failed":
            # The emergency longitudinal channel can brake immediately within saturation.
            command[0] = request[0]
        self.last = command.copy()
        if self.mpc is not None:
            if self.mpc._previous_command is None:
                self.mpc._previous_command = np.zeros((2, self.steps))
            self.mpc._previous_command[:, 0] = command
        return Command(float(command[0]), float(command[1]), prediction, elapsed, status, self.index)
