"""Stamped ROS synchronization and shared pose/message conversions."""
from collections import Counter
import json
from math import atan2, cos, isfinite, sin
from pathlib import Path
from time import monotonic_ns, perf_counter_ns

import numpy as np
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import TransformStamped, Vector3Stamped
from nav_msgs.msg import Odometry as OdometryMessage
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock as ClockMessage
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64, UInt64

from mushr_projects.control.reference import wrap
from mushr_projects.navigation.observations import Odometry
from mushr_mujoco_bridge.lifecycle import shutdown_request
from mushr_mujoco_bridge.sensors import header, NANOSECONDS

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
CLOCK_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
NATIVE = {"joint": (JointState, "/joint_states"), "imu": (Imu, "/imu/data"),
          "velocity": (Vector3Stamped, "/imu/velocity")}
INITIAL = {"joint": "/mushr/initial/joint_states", "imu": "/mushr/initial/imu",
           "velocity": "/mushr/initial/velocity", "scan": "/mushr/initial/scan"}
WHEELS = tuple(f"buddy_wheel_{corner}_throttle" for corner in ("fl", "fr", "bl", "br"))
STEER = "buddy_steering_wheel"
IMU_LEVER_M = .153


def nanoseconds(time):
    return time.sec * NANOSECONDS + time.nanosec


def vector(msg):
    return [msg.x, msg.y, msg.z]


def yaw(q):
    return atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def set_yaw(q, angle):
    q.z = sin(angle / 2)
    q.w = cos(angle / 2)


def xy_yaw(message):
    pose = message.pose.pose
    return np.array([pose.position.x, pose.position.y, yaw(pose.orientation)])


def twist_sample(sample):
    return np.array([sample.forward_speed, sample.lateral_speed - IMU_LEVER_M * sample.yaw_rate,
                     sample.yaw_rate])


def twist_covariance():
    # The validated circuit's independent velocimeter and gyro standard deviations.
    # Moving the twist to the rear axle induces a lateral/gyro cross term.
    transform = np.eye(3)
    transform[1, 2] = -IMU_LEVER_M
    return transform @ np.diag(np.square([.012, .012, .003])) @ transform.T


def planar_covariance(matrix):
    covariance = np.diag([0., 0., 1e6, 1e6, 1e6, 0.])
    covariance[np.ix_([0, 1, 5], [0, 1, 5])] = matrix
    return covariance.ravel().tolist()


def odometry(ns, frame, base, pose, covariance, twist, twist_cov):
    message = OdometryMessage(header=header(ns, frame), child_frame_id=base)
    message.pose.pose.position.x, message.pose.pose.position.y = map(float, pose[:2])
    set_yaw(message.pose.pose.orientation, pose[2])
    message.pose.covariance = planar_covariance(covariance)
    message.twist.twist.linear.x, message.twist.twist.linear.y, message.twist.twist.angular.z = map(float, twist)
    message.twist.covariance = planar_covariance(twist_cov)
    return message


def tf(ns, parent, child, pose):
    message = TransformStamped(header=header(ns, parent), child_frame_id=child)
    message.transform.translation.x, message.transform.translation.y = map(float, pose[:2])
    set_yaw(message.transform.rotation, pose[2])
    return message


def native_sample(bucket, ns, epoch, frames, radius):
    joint, imu, velocity = (bucket[k] for k in NATIVE)
    base, imu_frame = frames
    if (joint.header.frame_id != base or imu.header.frame_id != imu_frame or
            velocity.header.frame_id != imu_frame):
        raise ValueError("Unexpected native sensor frame")
    if len(set(joint.name)) != len(joint.name):
        raise ValueError("Duplicate joint names")
    angles = dict(zip(joint.name, joint.position))
    rates = dict(zip(joint.name, joint.velocity))
    fields = [imu.linear_acceleration.x, angles[STEER],
              float(np.mean([rates[name] for name in WHEELS]) * radius),
              velocity.vector.x, velocity.vector.y, imu.angular_velocity.z]
    if not all(map(isfinite, fields)):
        raise ValueError("Nonfinite native sensor sample")
    return Odometry((ns - epoch) / NANOSECONDS, *fields)


class Timeline:
    """Bounded ordering by acquisition stamp with an explicit clock watermark."""
    def __init__(self):
        self.buckets = {}
        self.committed = -1
        self.counts = Counter()
        self.latest = {}

    def insert(self, key, ns, message):
        self.counts["received_" + key] += 1
        if ns <= self.committed:
            self.counts["dropped_late_" + key] += 1
            return
        self.latest[key] = max(ns, self.latest.get(key, -1))
        bucket = self.buckets.setdefault(ns, {})
        if key in bucket:
            self.counts["dropped_duplicate_" + key] += 1
            return
        bucket[key] = message
        if len(self.buckets) > 256:
            for stream in self.buckets.pop(min(self.buckets)):
                self.counts["dropped_overflow_" + stream] += 1

    def reset(self, epoch):
        self.committed = epoch - 1
        self.latest = {stream: ns for stream, ns in self.latest.items() if ns >= epoch}
        for ns in [ns for ns in self.buckets if ns < epoch]:
            for stream in self.buckets.pop(ns):
                self.counts["dropped_reset_" + stream] += 1


class Component(Node):
    def __init__(self, name, reorder_s):
        super().__init__(name)
        defaults = {"frame_prefix": "", "map_frame": "map", "odom_frame": "odom",
                    "reorder_s": reorder_s, "max_gap_s": .30, "trace_dir": "", "reliable_sensors": False}
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        prefix = self.param("frame_prefix")
        self.base, self.imu = prefix + "base_link", prefix + "imu_link"
        self.map_frame, self.odom_frame = self.param("map_frame"), self.param("odom_frame")
        lag = self.param("reorder_s")
        gap = self.param("max_gap_s")
        if not isfinite(lag) or lag < 0 or not isfinite(gap) or not .1 <= gap <= 1.:
            raise ValueError("reorder_s must be finite and nonnegative. max_gap_s must be within [0.1, 1]")
        self.lag_ns = round(lag * NANOSECONDS)
        self.max_gap_ns = round(gap * NANOSECONDS)
        self.timeline = Timeline()
        self.watermark_streams = ()
        self.now_ns = -1
        self.epoch = None
        self.radius = None
        self.metrics = {}
        self.trace_file = None
        self.timing_file = None
        if self.param("trace_dir"):
            directory = Path(self.param("trace_dir"))
            directory.mkdir(parents=True, exist_ok=True)
            self.trace_file = (directory / f"{name}.jsonl").open("x", encoding="utf-8", buffering=1)
            self.timing_file = (directory / f"{name}_timing.jsonl").open("x", encoding="utf-8", buffering=1)
        self.create_subscription(ClockMessage, "/clock", self.clock, CLOCK_QOS)
        self.create_subscription(UInt64, "/mushr/sensor_epoch", self.receive_epoch, LATCHED)
        self.diagnostic = self.create_publisher(DiagnosticArray, f"/mushr/{name}/diagnostics", 10)
        self.create_timer(.02, self.advance, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.create_timer(.5, self.report, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def param(self, name):
        return self.get_parameter(name).value

    def native_inputs(self):
        self.watermark_streams = tuple(NATIVE)
        for key, (kind, topic) in NATIVE.items():
            self.subscribe(key, kind, topic)
            self.subscribe(key, kind, INITIAL[key], LATCHED)
        self.create_subscription(Float64, "/mushr/wheel_radius", self.receive_radius, LATCHED)

    def receive_radius(self, message):
        if isfinite(message.data) and message.data > 0.:
            self.radius = message.data

    def subscribe(self, key, kind, topic, qos=None):
        if qos is None:
            qos = QoSProfile(depth=50) if self.param("reliable_sensors") else qos_profile_sensor_data
        self.create_subscription(kind, topic, lambda msg: self.receive(key, msg), qos)

    def receive(self, key, message):
        ns = nanoseconds(message.header.stamp)
        self.timing("arrival_" + key, ns)
        if self.now_ns >= 0:
            self.metric("arrival_age_" + key + "_ms", (self.now_ns - ns) / 1e6)
        self.timeline.insert(key, ns, message)

    def receive_epoch(self, message):
        if self.epoch is None or message.data > self.epoch:
            self.epoch = message.data
            self.timeline.reset(self.epoch)
            self.on_epoch()

    def on_epoch(self):
        pass

    def clock(self, clock):
        self.now_ns = max(self.now_ns, nanoseconds(clock.clock))

    def ready(self):
        return self.epoch is not None

    def has_epoch_native(self):
        return all(key in self.timeline.buckets.get(self.epoch, {}) for key in NATIVE)

    def advance(self):
        if not self.ready():
            return
        cutoff = self.now_ns - self.lag_ns
        if self.watermark_streams and self.param("reliable_sensors"):
            # Reliable queues can drain at different speeds after a host stall.
            # Commit through the slowest stream, bounded by a three-second stall limit.
            progress = min(self.timeline.latest.get(key, self.epoch - 1) for key in self.watermark_streams)
            if self.now_ns - progress <= 3 * NANOSECONDS:
                cutoff = min(cutoff, progress)
        if cutoff <= self.timeline.committed:
            return
        for ns in sorted(t for t in self.timeline.buckets if t <= cutoff):
            bucket = self.timeline.buckets.pop(ns)
            self.metric("processing_age_ms", (self.now_ns - ns) / 1e6)
            start = perf_counter_ns()
            self.process(ns, bucket)
            self.metric("processing_wall_ms", (perf_counter_ns() - start) / 1e6)
        self.timeline.committed = cutoff

    def metric(self, key, value):
        count, total, maximum = self.metrics.get(key, (0, 0., -np.inf))
        self.metrics[key] = count + 1, total + value, max(maximum, value)

    def count(self, key, amount=1):
        self.timeline.counts[key] += amount

    def trace(self, ns, kind, **data):
        if self.trace_file:
            self.trace_file.write(json.dumps({"ns": ns, "kind": kind, **data}, allow_nan=False) + "\n")

    def timing(self, kind, source_ns):
        if self.timing_file:
            row = {"kind": kind, "source_ns": source_ns, "clock_ns": self.now_ns, "wall_ns": monotonic_ns()}
            self.timing_file.write(json.dumps(row) + "\n")

    def native(self, ns, bucket):
        if not any(key in bucket for key in NATIVE):
            return None
        missing = [key for key in NATIVE if key not in bucket]
        if missing:
            for key in missing:
                self.count("missing_" + key)
            return None
        try:
            return native_sample(bucket, ns, self.epoch, (self.base, self.imu), self.radius)
        except (ValueError, KeyError):
            self.count("dropped_invalid_native")
            return None

    def report(self):
        if self.now_ns < 0:
            return
        data = dict(self.timeline.counts)
        for key, (count, total, maximum) in self.metrics.items():
            data[key + "_mean"] = total / count
            data[key + "_max"] = maximum
        diagnostic = DiagnosticStatus(
            name=self.get_name(), hardware_id="mushr_ros2",
            level=DiagnosticStatus.WARN if getattr(self, "blocked", False) else DiagnosticStatus.OK,
            message="sensor pipeline metrics",
            values=[KeyValue(key=name, value=str(value)) for name, value in sorted(data.items())],
        )
        self.diagnostic.publish(DiagnosticArray(header=header(self.now_ns, self.base), status=[diagnostic]))


def spin(node_type, args):
    with shutdown_request() as stopping:
        rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
        node = None
        executor = SingleThreadedExecutor()
        try:
            node = node_type()
            executor.add_node(node)
            while not stopping() and rclpy.ok():
                executor.spin_once(timeout_sec=.1)
        except ExternalShutdownException:
            pass
        finally:
            executor.shutdown()
            if node is not None:
                if getattr(node, "trace_file", None):
                    node.trace_file.close()
                if getattr(node, "timing_file", None):
                    node.timing_file.close()
                executor.remove_node(node)
                node.destroy_node()
            rclpy.try_shutdown()
