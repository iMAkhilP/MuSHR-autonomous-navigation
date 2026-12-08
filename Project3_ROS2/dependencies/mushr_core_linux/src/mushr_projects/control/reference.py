"""Rear-axle reference paths in world metres, radians and seconds."""
from dataclasses import dataclass
from importlib import import_module
from pathlib import Path
import sys

import numpy as np
import yaml

from mushr_projects.resources import UPSTREAM
if not (UPSTREAM / "cvxpy_mpc/cvxpy_mpc.py").is_file():
    raise FileNotFoundError(f"Expected mpc_python checkout at {UPSTREAM}")
sys.path.insert(0, str(UPSTREAM))
utils = import_module("cvxpy_mpc.utils")
MPC = import_module("cvxpy_mpc.cvxpy_mpc").MPC
if Path(sys.modules[MPC.__module__].__file__).resolve() != UPSTREAM / "cvxpy_mpc/cvxpy_mpc.py":
    raise ImportError("cvxpy_mpc was loaded from outside the selected MuSHR checkout")
CONFIG = yaml.safe_load((UPSTREAM / "config/mpc.yaml").read_text())
WHEELBASE = CONFIG["model"]["vehicle"]["wheelbase"]
MAX_STEER, MAX_SPEED, MAX_ACCEL, MAX_STEER_RATE = 0.32, 1.2, 1.5, 1.5


def wrap(angle):
    return (angle + np.pi) % (2 * np.pi) - np.pi


@dataclass(frozen=True)
class Reference:
    xy: np.ndarray
    s: np.ndarray
    yaw: np.ndarray
    speed: np.ndarray
    curvature: np.ndarray

    @classmethod
    def from_xy(cls, xy, speed=0.65):
        xy = np.array(xy, dtype=float, copy=True)
        if xy.ndim != 2 or xy.shape[1] != 2 or len(xy) < 3 or not np.isfinite(xy).all():
            raise ValueError("A path needs at least three finite XY samples")
        s, length = utils.compute_path_arc_lengths(xy.T)
        if np.any(np.diff(s) < 1e-6):
            raise ValueError("Repeated consecutive waypoints")
        dx, dy = np.gradient(xy, s, axis=0, edge_order=2).T
        yaw = np.unwrap(np.arctan2(dy, dx))
        kappa = np.gradient(yaw, s, edge_order=2)
        speeds = np.broadcast_to(np.asarray(speed, dtype=float), s.shape)
        if not np.isfinite(speeds).all() or np.any(speeds <= 0) or np.any(speeds > MAX_SPEED):
            raise ValueError(f"Cruise speeds must be positive and at most {MAX_SPEED} m/s")
        steer = np.arctan(WHEELBASE * kappa)
        if np.max(np.abs(steer)) > MAX_STEER + 0.0001:
            raise ValueError(f"Reference exceeds steering bound: {np.max(np.abs(steer)):.4f} rad")
        # Limit speed where curvature changes sharply. Backward and forward passes
        # limit deceleration/acceleration into and out of these slow sections.
        rate = np.abs(np.gradient(steer, s))
        remaining = np.maximum(length - s, 0.0)
        speeds = np.minimum.reduce([speeds, MAX_STEER_RATE / np.maximum(rate, 1e-8),
                                    1.8 * remaining, np.sqrt(2 * 0.5 * remaining)])
        for i in range(len(speeds) - 2, -1, -1):
            speeds[i] = min(speeds[i], np.sqrt(speeds[i+1]**2 + 1.0 * (s[i+1] - s[i])))
        for i in range(1, len(speeds)):
            speeds[i] = min(speeds[i], np.sqrt(speeds[i-1]**2 + 1.0 * (s[i] - s[i-1])))
        return cls(xy, s, yaw, speeds, kappa)

    def nearest(self, state, previous):
        # Monotone progress plus a local search avoids switching branches at intersections.
        stop = max(previous + 1, int(np.searchsorted(self.s, self.s[previous] + 1.0)))
        delta = self.xy[previous:stop] - state[:2]
        return previous + int(np.argmin(np.sum(delta**2, axis=1)))

    def horizon(self, index, steps, dt):
        samples = np.empty(steps + 1)
        samples[0] = self.s[index]
        for k in range(steps):
            v = np.interp(samples[k], self.s, self.speed)
            samples[k + 1] = min(self.s[-1], samples[k] + dt * v)
        return np.array([np.interp(samples, self.s, channel)
                         for channel in (self.xy[:, 0], self.xy[:, 1], self.speed, self.yaw)])


def make_reference(name):
    if name in ("circle", "strong_curve"):
        radius = 1.3 if name == "circle" else 0.98
        angle = np.linspace(0, 2*np.pi if name == "circle" else np.pi, 301)
        xy = np.column_stack((radius*np.sin(angle), radius*(1-np.cos(angle))))
    elif name == "figure_eight":
        t = np.linspace(0, 2*np.pi, 641)
        xy = np.column_stack((4*np.sin(t), 1.35*np.sin(2*t)))
    elif name == "spline":
        waypoints = np.array([[0,0], [1.1,0.1], [2.4,0.8], [3.8,1], [5.2,0.6]])
        xy = utils.compute_path_from_wp(*waypoints.T, step=0.035)[:2].T
    elif name == "s_curve":
        x = np.linspace(0, 6, 181)
        xy = np.column_stack((x, 0.60*(1-np.cos(2*np.pi*x/6))))
    elif name in ("straight", "variable_speed", "lateral_offset", "heading_offset",
                  "terminal", "saturation", "solver_failure", "disturbance"):
        x = np.linspace(0, 4, 141)
        xy = np.column_stack((x, np.zeros_like(x)))
    else:
        raise ValueError(f"Unknown trajectory {name!r}")
    speed = 0.65
    if name == "variable_speed":
        speed = 0.58 + 0.24 * np.sin(2*np.pi*xy[:, 0]/4)
    return Reference.from_xy(xy, speed)
