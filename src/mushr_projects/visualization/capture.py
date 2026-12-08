"""Optional observers for physical replay, decision overlays and synchronized LiDAR."""
from collections import defaultdict
from dataclasses import asdict
import json

import numpy as np

from mushr_projects.control.reference import wrap
from mushr_projects.navigation.estimation import measured_twist
from mushr_projects.resources import writable_output
from mushr_projects.simulation import UPSTREAM_SHA
from .reconstruction import map_returns


STATE_FIELDS = ("qpos", "qvel", "ctrl", "act", "mocap_pos", "mocap_quat")


def xy_rows(points):
    xy = np.asarray(points).reshape(-1, 2)
    return xy[np.isfinite(xy).all(axis=1)].tolist()


class Capture:
    def __init__(self, folder=None):
        self.folder = folder
        self.camera_frames = []
        self.states = defaultdict(list)
        self.telemetry = defaultdict(list)
        self.scans = []
        self.overlays = []
        self.physics_observer = self.record_physics
        self.raw_time = 0.
        self.clouds = []
        self.metadata = {"upstream_sha": UPSTREAM_SHA, "boxes": []}
        self.scan_hits = []
        self.occupied = []

    def record_physics(self, plant):
        self.states["time"].append(float(plant.data.time))
        for name in STATE_FIELDS:
            self.states[name].append(getattr(plant.data, name).copy())
        self.states["chassis_wrench"].append(plant.data.xfrc_applied[plant.bid].copy())
        self.metadata["physics_timestep_s"] = plant.dt

    def sample(self, time, request, **overlay):
        self.states["observation_time"].append(time)
        self.states["request"].append(request)
        self.overlays.append(dict(time=time,**overlay))

    def route_fields(self, ref, index):
        return {"route": [] if ref is None else ref.xy.tolist()}

    def tracking(self, plant, controller, ref, state, command, index, projection, limit):
        preview = [] if command is None else xy_rows(command.prediction[:, :2])
        request = [np.nan, np.nan] if command is None else [command.accel, command.steer]
        self.sample(state.time, request, truth=state.tracking[:2].tolist(), speed=float(state.tracking[2]),
                    goal=ref.xy[-1].tolist(), **self.route_fields(ref, index), prediction=preview,
                    horizon=(ref.horizon(index, controller.steps, controller.dt)[:2].T.tolist()
                             if controller.kind == "mpc" and command is not None else []),
                    status=command.status if command else "stopped", reason="", replanned=False)

    def start(self, cfg, case, plant, instruments, mission):
        self.metadata.update(boxes=[asdict(b) for b in plant.boxes],
                             calibration=instruments.calibration())
        self.raw_pose = np.asarray(cfg["known_launch_pose"],dtype=float).copy()
        self.metadata["odometry_source"] = ("circuit_integrity_odometry" if hasattr(mission,"gyro_pose")
                                            else "recorded_native_twist_integration")

    def odometry(self, sample, values):
        self.pose_time = sample.time

    def record_odometry(self, sample, mission):
        if hasattr(mission,"gyro_pose"):
            pose = mission.gyro_pose
        else:
            dt = sample.time-self.raw_time
            delta, _ = measured_twist(sample,self.raw_pose[2],dt)
            self.raw_pose[:2] += delta
            self.raw_pose[2] = wrap(self.raw_pose[2]+dt*sample.yaw_rate)
            pose = self.raw_pose
        self.raw_time = sample.time
        self.telemetry["odometry_time"].append(sample.time)
        self.telemetry["odometry"].append([*pose,sample.forward_speed])
        self.telemetry["wheel_speed"].append(sample.wheel_speed)

    def record_estimate(self, time, mission):
        self.telemetry["ekf_time"].append(time)
        self.telemetry["ekf"].append(mission.ekf.x.copy())

    def scan(self, time, scan, mission):
        points = map_returns(scan,mission.ekf.x)
        valid_count = int(np.count_nonzero(scan.valid))
        if len(points)!=valid_count:
            raise ValueError("A valid LiDAR return could not be transformed into the map frame")
        self.scan_hits = points[:,:2].tolist()
        self.occupied = mission.grid.obstacles().tolist()
        self.scans.append(dict(time=float(scan.time),points=points.tolist(),valid_count=valid_count))

    def frame(self, time, frame):
        if self.folder is not None:
            from PIL import Image

            file = f"sensors/camera_{len(self.camera_frames):08d}.png"
            path = self.folder/file
            path.parent.mkdir(exist_ok=True)
            Image.fromarray(frame[0]).save(path)
            self.camera_frames.append(dict(time=time,boxes=frame[3],file=file))

    def timing(self, time, work):
        pass

    def cloud(self, scan, estimate):
        self.clouds.append((scan, self.pose_time, estimate.copy()))

    def control(self, decision, mission, plant, physical, clearance):
        ref = mission.reference
        self.sample(decision.time, [decision.acceleration, decision.steering],
                    truth=physical[:2].tolist(), estimate=mission.ekf.x[:3].tolist(),
                    speed=float(mission.ekf.x[3]), bypass=bool(getattr(mission,"diverting",False)),
                    goal=decision.goal[:2].tolist(), drive=decision.drive,
                    status=decision.status, reason=decision.reason, replanned=decision.replanned,
                    **self.route_fields(ref, mission.nearest),
                    horizon=[] if not decision.tracked else
                    ref.horizon(mission.nearest, mission.mpc.steps, mission.dt)[:2].T.tolist(),
                    prediction=xy_rows(decision.prediction[:, :2]),
                    hits=self.scan_hits, occupied=self.occupied)

    def save(self, folder):
        self.metadata.update(recording_version=2, physics_sampling="each_simulation_tick")
        np.savez_compressed(folder/"trajectory.npz", **self.states)
        if self.telemetry:
            np.savez_compressed(folder/"telemetry.npz", **self.telemetry)
        if self.scans:
            (folder/"scans.json").write_text(json.dumps(self.scans,allow_nan=False))
        (folder/"metadata.json").write_text(json.dumps(self.metadata, indent=2))
        (folder/"overlays.json").write_text(json.dumps(self.overlays, allow_nan=False))
        if self.camera_frames:
            (folder/"camera.json").write_text(json.dumps(self.camera_frames,allow_nan=False))
        if self.clouds:
            sensors = folder/"sensors"
            sensors.mkdir(exist_ok=True)
            for index, (scan, pose_time, estimate) in enumerate(self.clouds):
                np.savez_compressed(sensors/f"{index:08d}_cloud.npz", time=scan.time,
                                    pose_time=pose_time, estimated_pose=estimate, valid=scan.valid,
                                    ranges=scan.ranges, directions=scan.directions,
                                    origin=scan.origin, basis=scan.basis)


def capture(application, scenario, output, controller="mpc", seed=11):
    folder = writable_output(output)
    folder.mkdir(parents=True, exist_ok=False)
    observer = Capture(folder)
    if application == "track":
        from mushr_projects.applications.tracking import track
        result = track(scenario, controller, observer=observer.tracking, physics_observer=observer.physics_observer)
        observer.metadata["events"] = result.events
    elif application == "navigate":
        from mushr_projects.applications.autonomy import navigate
        result = navigate(scenario, seed, observer=observer)
    else:
        raise ValueError(f"Unknown application {application}")
    observer.metadata.update(application=application, scenario=scenario, seed=seed,
                             controller=controller, success=result.success, simulation_seconds=result.time,
                             loop_wall_seconds=result.runtime_s)
    observer.save(folder)
    return result
