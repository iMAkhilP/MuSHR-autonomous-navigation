"""Fixed-step physical MuSHR Nano vehicle using the pinned upstream MJCF."""
from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np

from mushr_projects.resources import ROOT, UPSTREAM_SHA
MODEL = ROOT / "third_party/mpc_python/mpc_python/models/mushr/mush_nano.xml"
WHEELS = tuple(f"buddy_wheel_{p}_throttle" for p in ("fl", "fr", "bl", "br"))


@dataclass(frozen=True)
class Box:
    name: str
    x: float
    y: float
    hx: float
    hy: float
    hz: float = .22
    moving: bool = False
    shape: str = "box"
    rgba: tuple = (.88, .12, .07, 1.)


@dataclass
class VehicleState:
    time: float
    chassis: np.ndarray
    rear: np.ndarray
    quat: np.ndarray
    rpy: np.ndarray
    world_velocity: np.ndarray
    body_velocity: np.ndarray
    omega: np.ndarray
    steering: float
    wheel_velocity: np.ndarray
    ctrl: np.ndarray
    com: np.ndarray
    rear_velocity: np.ndarray

    @property
    def tracking(self):
        return np.array([*self.rear[:2], self.rear_velocity[0], self.rpy[2]])


class Plant:
    steer_limit = .32
    steer_rate = 1.5
    speed_limit = 1.2
    accel_limit = 1.5
    wheel_names = WHEELS

    def __init__(self, boxes=(), *, barriers=(), settle=True):
        self.barriers = tuple(barriers)
        self.boxes = tuple(boxes)
        if len(set(b.name for b in self.boxes)) != len(self.boxes):
            raise ValueError("duplicate obstacle name")
        spec = mujoco.MjSpec.from_file(str(MODEL))
        for b in self.boxes:
            if min(b.hx, b.hy, b.hz) <= 0 or b.shape not in ("box", "cylinder"):
                raise ValueError(f"invalid obstacle {b}")
            if not np.all(np.isfinite([b.x,b.y,b.hx,b.hy,b.hz])):
                raise ValueError("nonfinite obstacle")
            body = spec.worldbody.add_body(name="object_" + b.name,
                                           pos=[b.x, b.y, b.hz], mocap=b.moving)
            kind = mujoco.mjtGeom.mjGEOM_BOX if b.shape == "box" else mujoco.mjtGeom.mjGEOM_CYLINDER
            size = [b.hx, b.hy, b.hz] if b.shape == "box" else [b.hx, b.hz, 0.]
            body.add_geom(name=b.name, type=kind, size=size, rgba=b.rgba, group=1)
        edge_names = [name for loop in self.barriers for name in loop.install(spec)]
        self.model = spec.compile()
        self.data = mujoco.MjData(self.model)
        m = self.model
        self.bid = m.body("buddy").id
        self.dt = float(m.opt.timestep)
        self._wheel_dofs = [m.joint(name).dofadr[0] for name in WHEELS]
        self._steer_q = m.joint("buddy_steering_wheel").qposadr[0]
        self._rear_offset = (m.body("buddy_wheel_bl").pos + m.body("buddy_wheel_br").pos) / 2
        self._rear_offset[2] = 0.  # planar rear-axle point at chassis-origin height
        self._geometry = {}
        self._moving = {}
        for b in self.boxes:
            self._geometry[m.geom(b.name).id] = b.name
            if b.moving:
                self._moving[b.name] = int(m.body("object_" + b.name).mocapid[0])
        self._objects = tuple(self._geometry)
        self._edges = np.asarray([m.geom(name).id for name in edge_names], dtype=int)
        self._geometry.update(zip(self._edges, edge_names))
        # Group selection changes ray visibility, independent of the contact masks.
        owner = m.body_rootid[m.geom_bodyid]
        m.geom_group[owner == self.bid] = 2
        self._colliders = np.flatnonzero((owner == self.bid) & ((m.geom_contype != 0) | (m.geom_conaffinity != 0)))
        self._drive = m.actuator("buddy_throttle_velocity").id
        self._steer = m.actuator("buddy_steering_pos").id
        self.gear = float(m.actuator_gear[self._drive, 0])
        self.reset(settle=settle)
        wheel = m.body("buddy_wheel_bl").geomadr[0]
        axes = self.data.geom_xmat[wheel].reshape(3, 3)
        self.wheel_radius = float(np.linalg.norm(axes[2] * m.geom_size[wheel]))
        self._time_to_live = 0.

    def reset(self, x=0., y=0., yaw=0., *, settle=True):
        if not np.all(np.isfinite([x,y,yaw])):
            raise ValueError("nonfinite initial pose")
        d, m = self.data, self.model
        mujoco.mj_resetData(m, d)
        d.qpos[:3] = [x - self._rear_offset[0]*np.cos(yaw),
                      y - self._rear_offset[0]*np.sin(yaw), .04]
        d.qpos[3:7] = [np.cos(yaw/2), 0., 0., np.sin(yaw/2)]
        mujoco.mj_forward(m, d)
        # Release the vehicle onto the ground under normal contact dynamics.
        for _ in range(50 if settle else 0):
            mujoco.mj_step(m, d)
        d.time = 0.
        mujoco.mj_forward(m, d)
        self._time_to_live = 0.
        self._speed_target = 0.
        self.min_obstacle_distance = self.min_barrier_distance = float("inf")
        return self.state()

    def steering_positions(self):
        """Measured central, front-left and front-right joint angles in radians."""
        names = ("buddy_steering_wheel", "buddy_wheel_fl_steering", "buddy_wheel_fr_steering")
        return {name: float(self.data.joint(name).qpos[0]) for name in names}

    def state(self):
        d, m = self.data, self.model
        r = d.xmat[self.bid].reshape(3, 3)
        roll = np.arctan2(r[2,1], r[2,2])
        pitch = np.arcsin(np.clip(-r[2,0], -1, 1))
        yaw = np.arctan2(r[1,0], r[0,0])
        # Free-joint translation DOFs use world axes, angular DOFs local axes.
        world_v = d.qvel[:3].copy()
        body_v = r.T @ world_v
        omega = d.qvel[3:6].copy()
        rear = d.xpos[self.bid] + r @ self._rear_offset
        rear_v = body_v + np.cross(omega, self._rear_offset)
        return VehicleState(float(d.time), d.xpos[self.bid].copy(), rear,
                            d.xquat[self.bid].copy(), np.array([roll,pitch,yaw]),
                            world_v, body_v, omega, float(d.qpos[self._steer_q]),
                            d.qvel[self._wheel_dofs].copy(), d.ctrl.copy(),
                            d.xipos[self.bid].copy(), rear_v)

    def command(self, accel, steer, dt=.1, *, measured_speed=None):
        if measured_speed is None:
            measured_speed = self.state().tracking[2]
        if not np.all(np.isfinite([accel,steer,dt,measured_speed])) or dt <= 0:
            self.halt()
            raise ValueError("invalid actuator command")
        delta = self.steer_rate * dt
        angle = np.clip(steer, -self.steer_limit, self.steer_limit)
        prev = self.data.ctrl[self._steer]
        self.data.ctrl[self._steer] = np.clip(angle, prev-delta, prev+delta)
        # Integrate a bounded wheel surface-speed setpoint with anti-windup.
        # The tracking-error clamp also limits wind-up if the vehicle is blocked.
        dv = np.clip(accel, -self.accel_limit, self.accel_limit) * dt
        self._speed_target = np.clip(self._speed_target + dv, measured_speed-.35, measured_speed+.35)
        self._speed_target = np.clip(self._speed_target, -self.speed_limit, self.speed_limit)
        self.data.ctrl[self._drive] = self._speed_target * self.gear / self.wheel_radius
        self._time_to_live = self.data.time + dt

    def halt(self):
        self._speed_target = 0.
        self.data.ctrl[self._drive] = 0.
        self._time_to_live = self.data.time

    def step(self, n=1, *, before_step=None):
        if not isinstance(n,(int,np.integer)) or n < 0:
            raise ValueError("step count must be a nonnegative integer")
        for _ in range(n):
            if self.data.time >= self._time_to_live - 1e-10:
                self.halt()
            if before_step is not None:
                before_step(self)
            mujoco.mj_step(self.model, self.data)
        mujoco.mj_forward(self.model, self.data)
        if not np.all(np.isfinite(self.data.qpos)) or not np.all(np.isfinite(self.data.qvel)):
            raise FloatingPointError("nonfinite MuJoCo state")

    def move(self, name, x, y):
        self.data.mocap_pos[self._moving[name], :2] = [x,y]
        mujoco.mj_forward(self.model, self.data)

    def contacts(self):
        names = set()
        for c in self.data.contact:
            a, b = map(int, c.geom)
            if c.dist <= 0:
                if a in self._geometry and b in self._colliders:
                    names.add(self._geometry[a])
                elif b in self._geometry and a in self._colliders:
                    names.add(self._geometry[b])
        return names

    def clearance(self):
        obstacle = min((mujoco.mj_geomDistance(self.model, self.data, int(g), obs, 50., None)
                        for g in self._colliders for obs in self._objects), default=float("inf"))
        self.min_obstacle_distance = min(self.min_obstacle_distance, obstacle)
        if not len(self._edges):
            return obstacle
        # Bounding spheres discard only pairs that provably cannot beat an exact distance.
        g, e = self._colliders, self._edges
        pos, radius = self.data.geom_xpos, self.model.geom_rbound
        delta = pos[g,None] - pos[e]
        lower = np.sqrt(np.einsum("ijk,ijk->ij",delta,delta)) - radius[g,None] - radius[e]
        first = np.unravel_index(np.argmin(lower), lower.shape)
        def distance(i,j):
            return mujoco.mj_geomDistance(self.model, self.data, int(g[i]), int(e[j]), 50., None)
        barrier = distance(*first)
        for i,j in zip(*np.nonzero(lower < barrier)):
            if lower[i,j] < barrier:
                barrier = min(barrier, distance(i,j))
        self.min_barrier_distance = min(self.min_barrier_distance, barrier)
        return min(obstacle,barrier)
