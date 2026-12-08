"""Fixed-step closed-loop tracking on the physical MuSHR plant."""
import json
from dataclasses import dataclass
from time import perf_counter
import numpy as np
from mushr_projects.resources import ROOT
from mushr_projects.control import Controller, make_reference
from mushr_projects.simulation import Plant

CONFIG = ROOT / "configs/project1/experiments.json"

def read_config():
    return json.loads(CONFIG.read_text())


def wrap(angle):
    return np.arctan2(np.sin(angle), np.cos(angle))


def errors(x, ref, index):
    """Project onto an adjacent line segment on the controller's current path branch."""
    candidates = np.unique(np.clip([index - 1, index], 0, len(ref.xy) - 2))
    d = ref.xy[candidates + 1] - ref.xy[candidates]
    v = x[:2] - ref.xy[candidates]
    t = np.clip(np.sum(d * v, axis=1) / np.maximum(np.sum(d * d, axis=1), 1e-15), 0, 1)
    delta = v - t[:, None] * d
    j = np.argmin(np.sum(delta**2, axis=1))
    i = candidates[j]
    heading = ref.yaw[i] + t[j] * wrap(ref.yaw[i + 1] - ref.yaw[i])
    s = ref.s[i] + t[j] * (ref.s[i + 1] - ref.s[i])
    speed = ref.speed[i] + t[j] * (ref.speed[i + 1] - ref.speed[i])
    lateral = delta[j] @ [-np.sin(heading), np.cos(heading)]
    return lateral, wrap(x[3] - heading), speed, s


def stopped(state, ref, progress, cfg):
    return (
        progress >= ref.s[-1] - 2 * cfg["goal_position_m"]
        and np.linalg.norm(state.tracking[:2] - ref.xy[-1]) <= cfg["goal_position_m"]
        and abs(wrap(state.tracking[3] - ref.yaw[-1])) <= cfg["goal_heading_rad"]
        and abs(state.body_velocity[0]) <= cfg["goal_longitudinal_m_s"]
        and abs(state.body_velocity[1]) <= cfg["goal_lateral_m_s"]
        and np.linalg.norm(state.omega) <= cfg["goal_angular_rad_s"]
    )



@dataclass
class TrackingResult:
    success: bool
    time: float
    held_since: float | None
    final_state: np.ndarray
    runtime_s: float

def track(scenario="straight", kind="mpc", *, observer=None, physics_observer=None,
          feedback=None, reference=None, barriers=()):
    """Optional feedback policy and sample observer enable controlled experiments."""
    cfg = read_config()
    case = cfg["scenarios"][scenario] if reference is None else {}
    dt = cfg["control_dt"]
    ref = make_reference(scenario) if reference is None else reference
    plant = Plant(barriers=barriers)
    controller = Controller(kind=kind, dt=dt)
    nstep = round(dt / plant.dt)
    if not np.isclose(nstep * plant.dt, dt):
        raise ValueError("Control period must contain an integer number of physics steps")
    tangent = ref.yaw[0]
    left = np.array([-np.sin(tangent), np.cos(tangent)])
    offset = case.get("offset_m", 0.0)
    initial = ref.xy[0] + left * offset
    plant.reset(*initial, tangent + case.get("heading_rad", 0.0))
    held_since = None
    max_seconds = 15.0 + 2.5 * ref.s[-1] / max(np.max(ref.speed), 0.2)
    limit = int(np.ceil(max_seconds / dt))
    start = perf_counter()
    index = 0
    for tick in range(limit + 1):
        state = plant.state()
        t = state.time
        x = np.asarray(state.tracking)
        if not np.all(np.isfinite(x)):
            raise FloatingPointError(f"Invalid tracking state at {t} s")
        cte, heading, speed, progress = errors(x, ref, index)
        if stopped(state, ref, progress, cfg):
            if held_since is None:
                held_since = t
        else:
            held_since = None
        success = held_since is not None and t - held_since >= cfg["hold_seconds"] - 1e-8
        advance = not success and tick < limit
        if advance:
            command = (controller.step(x, ref) if feedback is None else
                       feedback(controller, x, ref, tick, plant))
            index = command.index
            cte, heading, speed, progress = errors(x, ref, index)
            plant.command(command.accel, command.steer, dt=dt, measured_speed=x[2])
        else:
            command = None
        if observer is not None:
            observer(plant, controller, ref, state, command, index,
                     (cte, heading, speed, progress), limit)
        if not advance:
            if physics_observer is not None:
                physics_observer(plant)
            break
        plant.step(nstep, before_step=physics_observer)
    return TrackingResult(success, t, held_since, x.copy(), perf_counter()-start)

