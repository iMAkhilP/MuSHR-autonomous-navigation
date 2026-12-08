"""One ROS control authority around the standalone circuit mission."""
from dataclasses import dataclass
import json
from pathlib import Path
from time import monotonic_ns, perf_counter_ns

import numpy as np
from ackermann_msgs.msg import AckermannDriveStamped
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from nav_msgs.msg import Path as PathMessage
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.time import Time
from rosgraph_msgs.msg import Clock as ClockMessage
from sensor_msgs.msg import LaserScan, PointCloud2
from std_msgs.msg import Float64, UInt64
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection2DArray

from mushr_localization.localization import scan_from_message
from mushr_localization.transport import (CLOCK_QOS, INITIAL, LATCHED, NATIVE, header,
                                          nanoseconds, native_sample, set_yaw, spin, xy_yaw)
from mushr_projects.circuits import load_circuit
from mushr_projects.control.reference import MAX_SPEED, wrap
from mushr_projects.navigation.circuit import CircuitMission
from mushr_projects.navigation.estimation import DeadReckoning, propagate, rot
from mushr_projects.navigation.observations import CameraObservation
from mushr_projects.resources import ROOT

NANO = 1_000_000_000
TICK_NS = 10_000_000
CONTROL_NS = 10 * TICK_NS


@dataclass(frozen=True)
class Packet:
    message: object
    wall_ns: int


def path_message(now, frame, xy, yaw, step_ns=0):
    msg = PathMessage(header=header(now, frame))
    for index, (point, heading) in enumerate(zip(xy, yaw)):
        pose = PoseStamped(header=header(now + index * step_ns, frame))
        pose.pose.position.x, pose.pose.position.y = map(float, point)
        set_yaw(pose.pose.orientation, heading)
        msg.poses.append(pose)
    return msg


def diagnostic(now, name, status, fields):
    level = DiagnosticStatus.OK if status in ("ok", "finished", "shadow") else DiagnosticStatus.WARN
    return DiagnosticArray(header=header(now, "map"), status=[DiagnosticStatus(
        name=name, hardware_id="mushr_ros2", level=level, message=status,
        values=[KeyValue(key=k, value=str(v)) for k, v in fields.items()],
    )])


def epoch_integrity(spawn, anchor, current):
    """Express odom motion relative to the epoch start in the surveyed map."""
    if anchor is None or anchor.header.frame_id != "odom" or anchor.child_frame_id != "base_link":
        raise ValueError("Missing or invalid raw epoch anchor")
    origin, pose = xy_yaw(anchor), xy_yaw(current)
    indices = np.ix_([0, 1, 5], [0, 1, 5])
    before, after = (np.asarray(msg.pose.covariance).reshape(6, 6)[indices]
                     for msg in (anchor, current))
    if not np.isfinite(np.r_[origin, pose, before.ravel(), after.ravel()]).all():
        raise ValueError("Invalid odometry pose or covariance")
    for covariance in (before, after):
        if not np.allclose(covariance, covariance.T) or np.linalg.eigvalsh(covariance).min() < -1e-9:
            raise ValueError("Invalid odometry covariance")
    displacement = pose[:2] - origin[:2]
    heading = spawn[2] - origin[2]
    basis = np.eye(3)
    basis[:2, :2] = rot(heading)
    # The dead-reckoning transition matrices compose to this total-displacement
    # Jacobian. Remove only the propagated covariance from before this epoch.
    transition = np.eye(3)
    transition[:2, 2] = [-displacement[1], displacement[0]]
    relative = after - transition @ before @ transition.T
    relative = (relative + relative.T) / 2
    eigenvalues, vectors = np.linalg.eigh(relative)
    if eigenvalues.min() < -1e-9:
        raise ValueError("Inconsistent odometry epoch covariance")
    relative = (vectors * np.maximum(eigenvalues, 0.)) @ vectors.T
    return (np.r_[spawn[:2] + basis[:2, :2] @ displacement, wrap(heading + pose[2])],
            basis @ relative @ basis.T)


class Autonomy(Node):
    def __init__(self):
        super().__init__("autonomy")
        defaults = {
            "enabled": False, "circuit": "technical_v1", "full_circuit": False,
            "sector_start_m": 0., "sector_length_m": 12.,
            "source_max_age_s": .30, "native_max_age_s": .16, "perception_max_age_s": .55,
            "wall_max_age_s": 1.3, "control_phase_ticks": 2, "trace_path": "",
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.enabled = self.param("enabled")
        self.phase_ns = self.param("control_phase_ticks") * TICK_NS
        if not 0 <= self.phase_ns < CONTROL_NS:
            raise ValueError("control_phase_ticks must be from 0 to 9")
        self.limits = {name: round(self.param(name + "_max_age_s") * NANO)
                       for name in ("source", "native", "perception", "wall")}
        if any(value <= 0 for value in self.limits.values()):
            raise ValueError("Age limits must be positive")
        if self.limits["source"] > .5 * NANO:
            raise ValueError("Control projection supports at most 0.5 s of observation age")
        circuit = load_circuit(self.param("circuit"))
        sector = None if self.param("full_circuit") else (self.param("sector_start_m"), self.param("sector_length_m"))
        self.course = circuit.course(sector=sector)
        ref = self.course.ref
        self.spawn = np.array([*ref.xy[0], ref.yaw[0]])
        self.goal = np.array([*ref.xy[-1], ref.yaw[-1]])
        self.params = json.loads((ROOT / "configs/project2/navigation.json").read_text())
        self.latest_clock = self.epoch = None
        self.radius = None
        self.raw_epoch = None
        self.messages = {name: {} for name in (*NATIVE, "filtered", "raw", "grid", "cloud",
                                                "scan", "camera", "actuator")}
        self.trace_file = None
        trace = self.param("trace_path")
        if trace:
            path = Path(trace)
            path.parent.mkdir(parents=True, exist_ok=True)
            self.trace_file = path.open("x", encoding="utf-8", buffering=1)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.lidar = None
        self.drive_pub = self.create_publisher(AckermannDriveStamped, "/drive", 1) if self.enabled else None
        self.planned = self.create_publisher(PathMessage, "/mushr/autonomy/plan", LATCHED)
        self.predicted = self.create_publisher(PathMessage, "/mushr/autonomy/prediction", 5)
        self.horizon = self.create_publisher(PathMessage, "/mushr/autonomy/reference_horizon", 5)
        self.goal_pub = self.create_publisher(PoseStamped, "/mushr/autonomy/goal", LATCHED)
        self.status = self.create_publisher(DiagnosticArray, "/mushr/autonomy/status", 10)
        self.events = self.create_publisher(DiagnosticArray, "/mushr/autonomy/events", 10)
        for key, (kind, topic) in NATIVE.items():
            self.subscribe(key, kind, topic, 50)
            self.subscribe(key, kind, INITIAL[key], LATCHED)
        self.subscribe("filtered", Odometry, "/odometry/filtered", 50)
        self.subscribe("raw", Odometry, "/wheel/odometry", 50)
        self.subscribe("grid", OccupancyGrid, "/map", 5)
        self.subscribe("cloud", PointCloud2, "/perception/lidar/occupied_cells", 5)
        self.subscribe("scan", LaserScan, "/scan", 50)
        self.subscribe("scan", LaserScan, INITIAL["scan"], LATCHED)
        self.subscribe("camera", Detection2DArray, "/perception/camera/detections", 10)
        self.subscribe("actuator", DiagnosticArray, "/mushr/bridge/diagnostics", 10)
        self.create_subscription(ClockMessage, "/clock", self.clock, CLOCK_QOS)
        self.create_subscription(Float64, "/mushr/wheel_radius", self.wheel_radius, LATCHED)
        self.create_subscription(UInt64, "/mushr/sensor_epoch", self.reset_epoch, LATCHED)
        self.create_timer(.01, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def param(self, name):
        return self.get_parameter(name).value

    def clock(self, message):
        ns = nanoseconds(message.clock)
        if self.latest_clock is None or ns > self.latest_clock:
            self.latest_clock = ns
            self.clock_wall_ns = monotonic_ns()

    def wheel_radius(self, message):
        if np.isfinite(message.data) and message.data > 0.:
            self.radius = message.data

    def subscribe(self, key, kind, topic, qos):
        self.create_subscription(kind, topic, lambda msg: self.receive(key, msg), qos)

    def receive(self, key, message):
        ns = nanoseconds(message.header.stamp)
        if self.epoch is not None and ns < self.epoch:
            return
        if key == "raw" and ns == self.epoch and self.raw_epoch is None:
            self.raw_epoch = message
        stream = self.messages[key]
        if ns not in stream:
            stream[ns] = Packet(message, monotonic_ns())
        while len(stream) > 40:
            del stream[min(stream)]

    def reset_epoch(self, message):
        if self.epoch is not None and message.data <= self.epoch:
            return
        self.epoch = message.data
        anchor = self.messages["raw"].get(self.epoch)
        self.raw_epoch = anchor.message if anchor else None
        for series in self.messages.values():
            for ns in [ns for ns in series if ns < self.epoch]:
                del series[ns]
        x, y = self.spawn[:2]
        self.mission = CircuitMission(
            self.spawn, [self.goal], [x-12, x+12, y-12, y+12], self.params["grid_m"],
            CONTROL_NS / NANO, self.params["cruise_mps"], course=self.course,
        )
        self.last_slot = -1
        self.grid_stamp = None
        self.latest_plan = None
        self.map_points = None
        self.fault = ""
        self.route_revision = self.event_count = 0
        self.last_steering = 0.
        goal = path_message(self.epoch, "map", [self.goal[:2]], [self.goal[2]]).poses[0]
        self.goal_pub.publish(goal)

    def latest(self, names, now):
        common = set.intersection(*(set(self.messages[name]) for name in names))
        available = max((ns for ns in common if self.epoch <= ns <= now), default=None)
        return available

    def read(self, key, stamp):
        return self.messages[key][stamp].message

    def age(self, stamps, now, wall_ns):
        for names, stamp, max_age in stamps:
            if stamp is None:
                return "missing_" + names[0]
            if now - stamp > self.limits[max_age]:
                return "stale_" + names[0]
            if any(wall_ns - self.messages[name][stamp].wall_ns > self.limits["wall"] for name in names):
                return "wall_stale_" + names[0]
        return ""

    def update_map(self, ns):
        grid, cloud, laser, pose = (self.read(key, ns) for key in ("grid", "cloud", "scan", "filtered"))
        if (grid.header.frame_id != "map" or cloud.header.frame_id != "map" or
                laser.header.frame_id != "lidar_link" or pose.header.frame_id != "map" or
                not np.isclose(grid.info.resolution, self.params["grid_m"]) or
                not np.isclose(grid.info.origin.orientation.w, 1.) or
                any(abs(v) > 1e-8 for v in (grid.info.origin.orientation.x, grid.info.origin.orientation.y,
                                            grid.info.origin.orientation.z))):
            raise ValueError("Map and scan frames/resolution differ from mission configuration")
        cells = np.asarray(grid.data).reshape(grid.info.height, grid.info.width)
        if not np.isin(cells, [-1, 0, 100]).all():
            raise ValueError("Unexpected occupancy value")
        target = self.mission.grid
        origin = grid.info.origin.position
        target.origin = np.array([origin.x, origin.y])
        if not np.isfinite(target.origin).all():
            raise ValueError("Nonfinite map origin")
        target.bounds = [origin.x, origin.x + grid.info.width * target.cell,
                         origin.y, origin.y + grid.info.height * target.cell]
        target.observed = cells != -1
        target.log = np.where(cells == 100, 1., 0.)
        points = target.obstacles()
        if (cloud.point_step != 12 or cloud.height != 1 or cloud.is_bigendian or
                any(field.name != name or field.offset != i*4 for i, (field, name)
                    in enumerate(zip(cloud.fields, ("x", "y", "z")))) or len(cloud.fields) != 3):
            raise ValueError("Occupied cloud layout is incompatible")
        reported = np.frombuffer(cloud.data, "<f4").reshape(-1, 3)
        if (len(reported) != cloud.width or reported.shape != (len(points), 3) or
                not np.allclose(points, reported[:, :2], atol=2e-6) or np.any(reported[:, 2] != 0.)):
            raise ValueError("Occupied cloud and grid disagree")
        where = xy_yaw(pose)
        scan = scan_from_message(laser, (ns-self.epoch)/NANO, self.lidar)
        self.map_points = scan.rear_points()[scan.valid, :2] @ rot(where[2]).T + where[:2]
        self.grid_stamp = ns

    def current_state(self, observed_ns, now):
        estimate = self.read("filtered", observed_ns)
        raw = self.read("raw", observed_ns)
        if (estimate.header.frame_id != "map" or raw.header.frame_id != "odom" or
                estimate.child_frame_id != "base_link" or raw.child_frame_id != "base_link"):
            raise ValueError("Navigation odometry frames do not match")
        state = np.array([*xy_yaw(estimate), estimate.twist.twist.linear.x])
        raw_pose, raw_cov = epoch_integrity(self.spawn, self.raw_epoch, raw)
        if not np.isfinite(state).all():
            raise ValueError("Invalid filtered localization state")
        integrity = DeadReckoning(raw_pose)
        integrity.time = (observed_ns - self.epoch) / NANO
        integrity.covariance = raw_cov
        common = set.intersection(*(set(self.messages[k]) for k in NATIVE))
        first = max(t for t in common if t <= observed_ns)
        if observed_ns - first > self.limits["native"]:
            raise ValueError("Missing native input at measured pose time")
        times = [first, *sorted(ns for ns in common if observed_ns < ns <= now)]
        last = observed_ns
        for index, t in enumerate(times):
            bucket = {key: self.read(key, t) for key in NATIVE}
            latest = native_sample(bucket, t, self.epoch, ("base_link", "imu_link"), self.radius)
            end = times[index+1] if index+1 < len(times) else now
            while last < end:
                stop = min(last + CONTROL_NS, end)
                state, _ = propagate(state, np.clip(latest.acceleration, -2, 2), latest.steering, (stop-last)/NANO)
                integrity.advance((stop - self.epoch)/NANO, latest)
                last = stop
        return state, integrity, latest

    def send(self, now, speed, steer, acceleration):
        if not self.drive_pub:
            return None
        msg = AckermannDriveStamped(header=header(now, "base_link"))
        msg.drive.speed = float(speed)
        msg.drive.steering_angle = float(steer)
        msg.drive.acceleration = float(acceleration)
        published = monotonic_ns()
        self.drive_pub.publish(msg)
        return published

    def report(self, now, status, fields):
        self.status.publish(diagnostic(now, "mushr_autonomy", status, fields))
        if self.trace_file:
            self.trace_file.write(json.dumps({"decision_ns": now, "status": status, **fields},
                                             allow_nan=False) + "\n")

    def stop(self, now, reason, fields=None):
        stopped = self.send(now, 0., self.last_steering, 0.)
        self.report(now, reason, {**(fields or {}), "drive": False, "command_publish_wall_ns": stopped})

    def tick(self):
        now = self.latest_clock
        if now is None or self.epoch is None or now < self.epoch + self.phase_ns:
            return
        wall = monotonic_ns()
        slot = (now - self.epoch - self.phase_ns) // CONTROL_NS
        if slot <= self.last_slot or wall - self.clock_wall_ns > self.limits["wall"]:
            return
        target_tick = self.epoch + (slot + 1) * CONTROL_NS
        missed = max(0, slot - self.last_slot - 1)
        self.last_slot = slot
        fields = {"tick": int(slot), "target_apply_ns": int(target_tick), "missed_ticks": int(missed),
                  "decision_wall_ns": wall}
        if self.fault or self.mission.finished or self.mission.aborted:
            self.stop(now, self.fault or ("finished" if self.mission.finished else "safe_stop"), fields)
            return
        if now >= target_tick:
            self.stop(now, "late_control_slot", fields)
            return

        observed_keys = ("filtered", "raw")
        map_keys = ("grid", "cloud", "scan", "filtered")
        native_keys = tuple(NATIVE)
        observed_ns, map_ns, native_ns, camera_ns, actuator_ns = (
            self.latest(keys, now) for keys in
            (observed_keys, map_keys, native_keys, ("camera",), ("actuator",))
        )
        fields.update(candidate_observation_ns=observed_ns,
                      candidate_state_age_ns=now-observed_ns if observed_ns is not None else None,
                      candidate_map_age_ns=now-map_ns if map_ns is not None else None)
        reason = self.age(((observed_keys, observed_ns, "source"),
                           (map_keys, map_ns, "perception"),
                           (native_keys, native_ns, "native"),
                           (("camera",), camera_ns, "perception"),
                           (("actuator",), actuator_ns, "native")), now, wall)
        if reason or self.radius is None:
            self.stop(now, reason or "missing_wheel_radius", fields)
            return
        if actuator_ns != target_tick - CONTROL_NS:
            self.stop(now, "missing_current_actuator_feedback", fields)
            return
        if self.lidar is None:
            try:
                self.lidar = self.tf_buffer.lookup_transform("base_link", "lidar_link", Time()).transform
            except TransformException:
                self.stop(now, "missing_lidar_tf", fields)
                return
        try:
            state, integrity, sample = self.current_state(observed_ns, now)
            replan = map_ns != self.grid_stamp
            if replan:
                self.update_map(map_ns)
            self.mission.safety_points = (self.map_points - state[:2]) @ rot(state[2])
            self.mission.native = sample
            camera = self.read("camera", camera_ns)
            if camera.header.frame_id != "camera_optical_frame":
                raise ValueError("Unexpected camera detection frame")
            self.mission.observe_camera(CameraObservation((camera_ns-self.epoch)/NANO, bool(camera.detections)))
            act = self.read("actuator", actuator_ns)
            feedback = {item.key: item.value for item in act.status[0].values}
            target = float(feedback["speed_target_mps"])
            if not np.isfinite(target) or abs(target) > MAX_SPEED + 1e-8:
                raise ValueError("Invalid applied drive target")
            preceding = self.mission.mpc.last.tolist()
            start = perf_counter_ns()
            decision = self.mission.decide((now-self.epoch)/NANO, check_route=replan, state=state,
                                           integrity=(integrity.pose, integrity.covariance))
        except (ValueError, KeyError, IndexError, np.linalg.LinAlgError) as exc:
            self.stop(now, "invalid_inputs", {**fields, "reason": str(exc)})
            return

        solve_wall = (perf_counter_ns() - start) / 1e6
        if self.mission.reference is not self.latest_plan:
            self.latest_plan = self.mission.reference
            self.route_revision += 1
            if self.latest_plan is None:
                self.planned.publish(PathMessage(header=header(now, "map")))
            else:
                self.planned.publish(path_message(now, "map", self.latest_plan.xy, self.latest_plan.yaw))
        for event in self.mission.events[self.event_count:]:
            self.events.publish(diagnostic(now, "mushr_autonomy/event", event["event"], event))
            if self.trace_file:
                self.trace_file.write(json.dumps({"event_ns": now, **event}, allow_nan=False) + "\n")
        self.event_count = len(self.mission.events)
        if decision.tracked:
            ref = self.mission.reference.horizon(self.mission.nearest, self.mission.mpc.steps,
                                                 self.mission.dt)
            self.horizon.publish(path_message(now, "map", ref[:2].T, ref[3], CONTROL_NS))
            if np.isfinite(decision.prediction).all():
                self.predicted.publish(path_message(now, "map", decision.prediction[:, :2],
                                                    decision.prediction[:, 3], CONTROL_NS))
        fields.update(observation_ns=observed_ns, state_age_ns=now-observed_ns, native_ns=native_ns,
                      map_ns=map_ns, camera_ns=camera_ns, actuator_feedback_ns=actuator_ns,
                      ekf_arrival_wall_ns=self.messages["filtered"][observed_ns].wall_ns,
                      projected_state=state.tolist(), raw_pose=integrity.pose.tolist(),
                      progress_m=float(self.course.ref.s[self.mission.progress_index]),
                      route_revision=self.route_revision, route_replanned=decision.replanned,
                      solver_status=decision.status, reason=decision.reason, prediction_available=bool(
                          decision.tracked and np.isfinite(decision.prediction).all()),
                      mpc_wall_ms=decision.control_seconds*1000, plan_wall_ms=decision.planning_seconds*1000,
                      work_wall_ms=solve_wall, mpc_preceding_command=preceding,
                      preceding_bridge_target_mps=target, preceding_bridge_status=act.status[0].message,
                      camera_detections=len(camera.detections),
                      requested_accel=decision.acceleration if np.isfinite(decision.acceleration) else None,
                      requested_steer=decision.steering if np.isfinite(decision.steering) else None)
        if not np.isfinite([decision.acceleration, decision.steering]).all() or decision.status == "failed":
            self.fault = "solver_failure"
            self.stop(now, self.fault, fields)
        elif not self.enabled:
            self.report(now, "shadow", {**fields, "drive": False, "would_drive": decision.drive})
        elif not decision.drive or solve_wall > 150.:
            self.stop(now, "finished" if self.mission.finished else
                      ("late_solve" if solve_wall > 150. else decision.status), fields)
        else:
            speed = float(np.clip(target + self.mission.dt * decision.acceleration, -MAX_SPEED, MAX_SPEED))
            self.last_steering = decision.steering
            sent = self.send(now, speed, self.last_steering, abs(decision.acceleration))
            self.report(now, decision.status, {**fields, "drive": True, "speed_target_mps": speed,
                                               "command_publish_wall_ns": sent})

def main(args=None):
    spin(Autonomy, args)
