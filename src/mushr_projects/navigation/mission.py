"""Stateful navigation policy. All inputs use the rear-axle convention and SI units."""
from dataclasses import dataclass
from time import perf_counter
import numpy as np
from mushr_projects.control import Controller, Reference
from mushr_projects.control.reference import MAX_ACCEL, WHEELBASE, wrap
from .estimation import Anchor, Filter
from .observations import CameraObservation, Odometry, Scan
from .planning import Grid, clear, plan

def at_goal(x, goal, vy, wz):
    return (np.linalg.norm(x[:2]-goal[:2]) < .105 and abs(wrap(x[2]-goal[2])) < .14
            and abs(x[3]) < .045 and abs(vy) < .04 and abs(wz) < .075)

@dataclass(frozen=True)
class Preview:
    xy: np.ndarray
    yaw: np.ndarray

@dataclass(frozen=True)
class Decision:
    time: float
    acceleration: float
    steering: float
    drive: bool
    goal: np.ndarray
    status: str
    reason: str
    finished: bool
    replanned: bool
    prediction: np.ndarray
    planning_seconds: float
    control_seconds: float
    tracked: bool

class MissionController:
    def __init__(self, initial, goals, bounds, resolution, dt, cruise_speed):
        self.goals = np.asarray(goals)
        self.dt, self.cruise_speed = dt, cruise_speed
        self.ekf = Filter(initial)
        self.initial = np.array(initial)
        self.grid = Grid(bounds, resolution)
        self.mpc = Controller(dt=dt)
        self.reference: Reference | None = None
        self.anchor = None
        self.nearest = self.goal_index = 0
        self.hold = self.previous_steer = 0.
        self.finished = False
        self.native: Odometry | None = None
        self.camera: CameraObservation | None = None
        self.safety_points = np.empty((0,2))

    def observe_odometry(self, sample: Odometry):
        self.ekf.predict(sample.time, np.clip(sample.acceleration,-2,2), self.previous_steer)
        self.ekf.speed_update(sample.forward_speed,1,.04,"velocity")
        self.ekf.speed_update(sample.wheel_speed,1,.15,"wheel")
        self.ekf.speed_update(sample.yaw_rate,np.tan(sample.steering)/WHEELBASE,.09,"gyro")
        self.previous_steer = sample.steering
        self.native = sample

    def observe_scan(self, scan: Scan):
        """Fuse then integrate this scan; return the two measured stage durations."""
        start = perf_counter()
        self.safety_points = scan.rear_points()[scan.valid,:2]
        self.correct_scan(scan)
        mapped = perf_counter()
        self.grid.integrate(scan,self.ekf.x)
        return mapped-start, perf_counter()-mapped

    def correct_scan(self, scan):
        if self.anchor is None:
            self.anchor = Anchor(self.safety_points,self.initial)
        else:
            measured = self.anchor.match(self.safety_points,self.ekf.x)
            if measured is not None:
                self.ekf.pose_update(measured)

    def observe_camera(self, sample: CameraObservation):
        self.camera = sample

    def select_route(self, x, goal):
        if self.reference is not None and clear(self.reference,self.grid,self.nearest):
            return False
        self.reference = plan(x[:3],goal,self.grid,self.cruise_speed)
        self.nearest = 0
        return True

    def terminal_enabled(self):
        return True

    def decide(self, time, *, check_route):
        if self.native is None:
            raise ValueError("A control update requires odometry")
        x = self.ekf.x
        goal = self.goals[self.goal_index]
        terminal = self.terminal_enabled()
        close = terminal and np.linalg.norm(x[:2]-goal[:2]) < .09 and abs(wrap(x[2]-goal[2])) < .14
        self.hold = self.hold+self.dt if terminal and at_goal(x,goal,self.native.lateral_speed,self.native.yaw_rate) else 0.
        if self.hold >= .9:
            if self.goal_index == len(self.goals)-1:
                self.finished = True
            else:
                self.goal_index += 1
                goal = self.goals[self.goal_index]
                self.reference, self.hold, close = None, 0., False
        started = perf_counter()
        replanned = self.select_route(x,goal) if not close and check_route else False
        plan_time = perf_counter()-started if not close and check_route else 0.
        solve_time = 0.
        prediction = np.full((self.mpc.steps+1,4),np.nan)
        status = "hold" if close else "blocked"
        reason = "goal proximity" if close else "no feasible route"
        accel = steer = 0.
        tracked = self.reference is not None and not close and not self.finished
        if tracked:
            started = perf_counter()
            cmd = self.mpc.step(x[[0,1,3,2]],self.reference)
            solve_time = perf_counter()-started
            self.nearest = cmd.index
            accel, steer, prediction, status = cmd.accel, cmd.steer, cmd.prediction, cmd.status
            p = self.safety_points
            danger = ((p[:,0]>-.08) & (p[:,0]<.40+max(0,x[3])**2/2) & (abs(p[:,1])<.18)).any()
            reason = "tracking" if status=="ok" else "controller fallback"
            if danger:
                status, reason = "emergency", "near-field obstacle"
            elif status=="ok" and not clear(Preview(prediction[:,:2],prediction[:,3]),self.grid):
                status, reason = "emergency", "predicted footprint obstructed"
            elif self.camera is not None and self.camera.obstacle_visible and x[3]>.44:
                accel = min(accel,max(-MAX_ACCEL,3*(.44-x[3])))
                reason = "camera speed reduction"
        drive = status not in ("hold","blocked","emergency") and not self.finished
        return Decision(time,accel,steer,drive,goal.copy(),status,reason,self.finished,
                        replanned,prediction,plan_time,solve_time,tracked)

