"""MuJoCo adapter and fixed-step scheduler for a navigation mission."""
from collections import defaultdict
from dataclasses import dataclass
import json
from time import perf_counter
import numpy as np
from mushr_projects.resources import ROOT
from mushr_projects.simulation import Plant, Box
from mushr_projects.navigation.sensing import Instruments, Settings
from mushr_projects.navigation.observations import Odometry, CameraObservation
from mushr_projects.navigation.mission import MissionController, at_goal

CFG = ROOT / "configs/project2/navigation.json"

def scene(cfg,case):
    boxes=[Box(*r,rgba=(.52,.56,.60,1)) for r in cfg["walls"]]
    for name,x,y,hx,hy,shape in case.get("objects",[]):
        boxes.append(Box(name,x,y,hx,hy,shape=shape))
    if "mover" in case:
        x,y,*_=case["mover"]
        boxes.append(Box("gate",x,y,.22,.25,moving=True))
    return boxes


def schedule(hz,physics_dt):
    if hz<=0 or not np.isclose(round(1/(hz*physics_dt))*physics_dt,1/hz):
        raise ValueError("Rate must align with physics ticks")
    return round(1/(hz*physics_dt))


@dataclass(frozen=True)
class MissionResult:
    success: bool
    time: float
    estimated_finish: bool
    physical_hold_s: float
    minimum_clearance_m: float
    contacts: list
    final_state: np.ndarray
    runtime_s: float
    barrier_clearance: float = float("inf")
    obstacle_clearance: float = float("inf")

def navigate(name="integrated", seed=11, *, observer=None, config=None, mission_factory=MissionController, barriers=()):
    """Run one mission. Observer callbacks are synchronous and optional."""
    cfg = json.loads(CFG.read_text()) if config is None else config
    case = cfg["cases"][name]
    boxes = scene(cfg,case)
    plant = Plant(boxes, barriers=barriers)
    initial = cfg["known_launch_pose"]
    plant.reset(*initial)
    settings = Settings(noise=case.get("noise",1.),**cfg["sensors"])
    instruments = Instruments(plant,seed,settings)
    dt = 1/cfg["control_hz"]
    control_ticks = schedule(cfg["control_hz"],plant.dt)
    periods = {k:schedule(getattr(settings,k+"_hz"),plant.dt) for k in ("native","scan","camera","cloud")}
    if periods["native"] > control_ticks:
        raise ValueError("MPC requires fresh odometry at the control frequency")
    mission = mission_factory(initial,case["goals"],cfg["map_bounds"],cfg["grid_m"],dt,cfg["cruise_mps"])
    previous_contacts = set()
    contacts = []
    stable_truth = 0.
    minimum_clearance = 100.
    work = defaultdict(float)
    last_tick = round(cfg["timeout_s"]/plant.dt)
    start = perf_counter()
    physics_observer = getattr(observer,"physics_observer",None)
    observe_raw = getattr(observer,"record_odometry",None)
    observe_estimate = getattr(observer,"record_estimate",None)
    try:
        if observer is not None:
            observer.start(cfg,case,plant,instruments,mission)
        for tick in range(last_tick+1):
            tic = perf_counter()
            t = tick*plant.dt
            if "mover" in case:
                x,y0,y1,t0,t1 = case["mover"]
                plant.move("gate",x,np.interp(t,[t0,t1],[y0,y1]))
            if tick%periods["native"]==0:
                lap = perf_counter()
                vals = {k:r.values for k,r in instruments.native().items()}
                work["native"] += perf_counter()-lap
                lap = perf_counter()
                sample = Odometry(t,vals["accelerometer"][0],vals["steering"][0],
                                  float(np.mean(vals["wheels"])*plant.wheel_radius),
                                  vals["velocimeter"][0],vals["velocimeter"][1],vals["gyro"][2])
                mission.observe_odometry(sample)
                work["estimation"] += perf_counter()-lap
                if observer is not None:
                    observer.odometry(sample,vals)
                if observe_raw is not None:
                    observe_raw(sample,mission)
            scan_due = tick%periods["scan"]==0
            if scan_due:
                lap = perf_counter()
                scan = instruments.scan()
                work["lidar"] += perf_counter()-lap
                estimation, mapping = mission.observe_scan(scan)
                work["estimation"] += estimation
                work["mapping"] += mapping
                if observer is not None:
                    observer.scan(t,scan,mission)
            if observe_estimate is not None and (scan_due or tick%periods["native"]==0):
                observe_estimate(t,mission)
            if tick%periods["camera"]==0:
                lap = perf_counter()
                frame = instruments.camera()
                mission.observe_camera(CameraObservation(t,bool(frame[3])))
                work["camera"] += perf_counter()-lap
                if observer is not None:
                    observer.frame(t,frame)
            if tick%periods["cloud"]==0:
                lap = perf_counter()
                cloud = instruments.scan(True)
                work["cloud"] += perf_counter()-lap
                if observer is not None:
                    observer.cloud(cloud,mission.ekf.x)
            if tick%control_ticks==0:
                decision = mission.decide(t,check_route=scan_due)
                work["planning"] += decision.planning_seconds
                work["mpc"] += decision.control_seconds
                if decision.drive:
                    plant.command(decision.acceleration,decision.steering,dt,measured_speed=mission.ekf.x[3])
                else:
                    plant.halt()
                truth = plant.state()
                physical = truth.tracking[[0,1,3,2]]
                stable_truth = stable_truth+dt if at_goal(physical,mission.goals[-1],truth.body_velocity[1],truth.omega[2]) else 0.
                clearance = plant.clearance()
                minimum_clearance = min(minimum_clearance,clearance)
                if observer is not None:
                    observer.control(decision,mission,plant,physical,clearance)
            if not mission.finished and tick<last_tick:
                plant.step(before_step=physics_observer)
                minimum_clearance = min(minimum_clearance,plant.clearance())
                current = plant.contacts()
                contacts.extend((float(plant.data.time),g) for g in current-previous_contacts)
                previous_contacts = current
            work["loop"] += perf_counter()-tic
            if (tick+1)%control_ticks==0 or mission.finished or tick==last_tick:
                if observer is not None:
                    observer.timing(t,work)
                work.clear()
            if mission.finished or getattr(mission,"aborted",False):
                break
        if physics_observer is not None:
            physics_observer(plant)
    finally:
        instruments.close()
    return MissionResult(bool(mission.finished and not contacts and stable_truth>=.5),t,
                         mission.finished,stable_truth,minimum_clearance,contacts,physical,perf_counter()-start,
                         plant.min_barrier_distance,plant.min_obstacle_distance)

