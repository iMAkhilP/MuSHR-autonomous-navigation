"""Run an ordered circuit mission with optional replay evidence."""
from collections import Counter
from dataclasses import asdict
from mushr_projects.simulation.barriers import circuit_barriers
import json
from functools import partial

import numpy as np

from mushr_projects.circuits import load_circuit

from mushr_projects.resources import writable_output
from mushr_projects.visualization.capture import Capture
from .tracking import errors, track


class CircuitObserver(Capture):
    def __init__(self, course, folder):
        super().__init__(folder)
        self.course = course
        if not folder:
            self.physics_observer = self.record_odometry = self.record_estimate = None
        self.routes = {0: course.ref.xy}
        self.last_route = None
        self.route_id = 0
        self.truth_index = 0
        self.history = []
        self.statuses = Counter()
        self.events = []
        self.localization = []
        if folder:
            folder.mkdir(parents=True, exist_ok=False)
            (folder/"sensors").mkdir()

    def route_fields(self, ref, index):
        if ref is self.course.ref:
            self.route_id = 0
        elif ref is not None and ref is not self.last_route:
            self.route_id = len(self.routes)
            self.routes[self.route_id] = ref.xy
        self.last_route = ref
        return dict(route_id=-1 if ref is None else self.route_id,route_index=int(index))

    def tracking(self, plant, controller, ref, state, command, index, projection, limit):
        cte, heading, _, progress = projection
        self.history.append([state.time, progress, cte, heading, *state.tracking, progress, 0.])
        self.statuses[command.status if command else "end"] += 1
        if self.folder:
            super().tracking(plant,controller,ref,state,command,index,projection,limit)
            self.station(progress)

    def station(self, progress):
        self.overlays[-1].update(progress_m=float(progress),
                                 lap_index=int(progress/self.course.lap_length))

    def control(self, decision, mission, plant, physical, clearance):
        # Simulator truth is an evaluation channel, outside the decision interface.
        x = physical[[0,1,3,2]]
        self.truth_index = self.course.ref.nearest(x,self.truth_index)
        cte,heading,_,s = errors(x,self.course.ref,self.truth_index)
        progress = self.course.ref.s[mission.progress_index]
        self.history.append([decision.time,s,cte,heading,*x,progress,np.linalg.norm(x[:2]-mission.ekf.x[:2])])
        self.statuses[decision.status] += 1
        if self.folder:
            super().control(decision,mission,plant,physical,clearance)
            self.station(progress)
        self.events = mission.events
        self.scan_fixes = mission.scan_fixes
        self.launch_points = mission.launch_scan_points
        self.wall_fixes = mission.wall_fixes

    def scan(self, time, scan, mission):
        if self.folder:
            super().scan(time,scan,mission)
            if mission.scan_diagnostic is not None:
                self.localization.append(mission.scan_diagnostic)


    def cloud(self, scan, estimate):
        if self.folder:
            np.savez_compressed(self.folder/"sensors"/f"{round(scan.time*1000):08d}_cloud.npz",
                                time=scan.time,pose_time=self.pose_time,estimated_pose=estimate,
                                ranges=scan.ranges,valid=scan.valid,directions=scan.directions,
                                origin=scan.origin,basis=scan.basis)

    def finish(self,result,application,seed,controller,obstacles):
        h = np.asarray(self.history)
        ref = self.course.ref
        final_error = np.linalg.norm(h[-1,4:6]-ref.xy[-1])
        reached = bool(result.success and h[-1,1]>=ref.s[-1]-.21)
        laps = 0 if self.course.sector else int(np.floor((h[-1,1]+(.21 if reached else 0))/self.course.lap_length))
        if not self.course.sector and not reached:
            laps = min(laps,round(ref.s[-1]/self.course.lap_length)-1)
        metrics = dict(success=reached,completed_laps=laps,sim_seconds=result.time,
                       target_m=ref.s[-1],physical_progress_m=h[-1,1],estimated_progress_m=h[-1,8],
                       driven_m=np.linalg.norm(np.diff(h[:,4:6],axis=0),axis=1).sum(),
                       cte_rmse_m=np.sqrt(np.mean(h[:,2]**2)),heading_rmse_rad=np.sqrt(np.mean(h[:,3]**2)),
                       terminal_error_m=final_error,terminal_speed_mps=h[-1,6],status_counts=dict(self.statuses))
        if application=="navigate":
            metrics.update(contacts=result.contacts,minimum_clearance_m=result.minimum_clearance_m,
                           minimum_barrier_clearance_m=result.barrier_clearance,
                           minimum_obstacle_clearance_m=result.obstacle_clearance,
                           stop_hold_s=result.physical_hold_s,final_estimation_error_m=h[-1,9],events=self.events,
                           launch_scan_points=self.launch_points,accepted_launch_scan_updates=self.scan_fixes,
                           accepted_wall_scan_updates=self.wall_fixes)
        else:
            metrics["stop_hold_s"] = result.time-result.held_since if result.held_since is not None else 0.
        if self.folder:
            self.metadata.update(application=application,controller=controller,
                                 sector_start_m=self.course.start,seed=seed,obstacles=obstacles,success=reached)
            super().save(self.folder)
            np.savez_compressed(self.folder/"routes.npz",**{str(k):v for k,v in self.routes.items()})
            np.savetxt(self.folder/"motion.csv",h,delimiter=",",comments="",
                       header="time,physical_s,cte,heading_error,x,y,speed,yaw,controller_s,estimation_error")
            if self.localization:
                (self.folder/"localization.json").write_text(json.dumps(self.localization,allow_nan=False))
            (self.folder/"metrics.json").write_text(json.dumps(metrics,indent=2))
        return metrics


def navigate_course(course,seed,count,observer,barriers=()):
    from mushr_projects.applications.autonomy import CFG,navigate
    from mushr_projects.navigation.circuit import CircuitMission,obstacles_for
    cfg = json.loads(CFG.read_text())
    ref = course.ref
    x,y = ref.xy[0]
    objects = obstacles_for(course,count,seed)
    cfg.update(known_launch_pose=[x,y,ref.yaw[0]],walls=[],map_bounds=[x-12,x+12,y-12,y+12],
               timeout_s=20.+ref.s[-1]*3.,cases={"circuit":dict(objects=objects,
                          goals=[[*ref.xy[-1],ref.yaw[-1]]])})
    return navigate("circuit",seed,observer=observer,config=cfg,
                    mission_factory=partial(CircuitMission,course=course,wall_faces=[b.inner for b in barriers]),
                    barriers=barriers)


def run(application, options):
    circuit = load_circuit(options.circuit, total_width=getattr(options,"track_width",None))
    barriers = circuit_barriers(circuit)
    course = circuit.course(options.laps,options.sector)
    folder = writable_output(options.record) if options.record else None
    observer = CircuitObserver(course,folder)
    observer.metadata.update(circuit=options.circuit, barriers=[asdict(loop) for loop in barriers],
                             total_width_m=circuit.validation["half_width_m"]*2)
    seed = getattr(options,"seed",None)
    controller = getattr(options,"controller","mpc")
    obstacles = getattr(options,"obstacles",0)
    if application=="track":
        result = track(kind=controller, reference=course.ref, observer=observer.tracking, barriers=barriers,
                       physics_observer=observer.physics_observer)
    else:
        result = navigate_course(course,seed,obstacles,observer,barriers)
    return observer.finish(result,application,seed,controller,obstacles)
