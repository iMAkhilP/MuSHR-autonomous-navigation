"""Stamped adapter for the standalone EKF, surveyed wall matcher and rolling grid."""
from bisect import bisect_left
from dataclasses import asdict
import json
from time import perf_counter_ns

import numpy as np
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import LaserScan, PointCloud2, PointField
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

from mushr_projects.circuits import load_circuit
from mushr_projects.control.reference import wrap
from mushr_projects.navigation.circuit import RollingGrid
from mushr_projects.navigation.estimation import Filter, observe_native, rot
from mushr_projects.navigation.observations import Scan
from mushr_projects.navigation.wall_matching import WallMatcher, correct_wall
from mushr_projects.resources import ROOT
from mushr_projects.simulation.barriers import circuit_barriers

from .transport import (Component, INITIAL, LATCHED, NANOSECONDS, header, nanoseconds,
                        odometry, spin, tf, twist_covariance, twist_sample, vector, xy_yaw)


def scan_from_message(message, time, transform):
    if (not len(message.ranges) or not np.isfinite([message.angle_min, message.angle_increment,
            message.range_min, message.range_max]).all() or message.angle_increment <= 0. or
            not 0. <= message.range_min < message.range_max or message.time_increment != 0.):
        raise ValueError("Invalid simultaneous planar scan")
    ranges = np.asarray(message.ranges)
    valid = np.isfinite(ranges) & (ranges >= message.range_min) & (ranges <= message.range_max)
    free = np.isposinf(ranges)
    angles = message.angle_min + np.arange(len(ranges)) * message.angle_increment
    direction = np.column_stack((np.cos(angles), np.sin(angles), np.zeros(len(angles))))
    q = transform.rotation
    basis = Rotation.from_quat([*vector(q), q.w]).as_matrix()
    return Scan(time, direction, ranges, valid, free, np.array(vector(transform.translation)),
                basis, message.range_max)


def grid_message(grid, ns, epoch, frame):
    message = OccupancyGrid(header=header(ns, frame))
    message.info.map_load_time = header(epoch, frame).stamp
    message.info.resolution = grid.cell
    message.info.height, message.info.width = grid.log.shape
    message.info.origin.position.x, message.info.origin.position.y = map(float, grid.origin)
    message.info.origin.orientation.w = 1.
    message.data = np.where(grid.observed, np.where(grid.log > .7, 100, 0), -1).astype(np.int8).ravel().tolist()
    return message


def occupied_cloud(grid, ns, frame):
    xy = grid.obstacles()
    points = np.column_stack((xy, np.zeros(len(xy)))).astype("<f4")
    fields = [PointField(name=name, offset=4*i, datatype=PointField.FLOAT32, count=1)
              for i, name in enumerate("xyz")]
    return PointCloud2(header=header(ns, frame), width=len(points), height=1, fields=fields,
                       point_step=12, row_step=12 * len(points), data=points.tobytes(), is_dense=True)


class Localization(Component):
    def __init__(self):
        super().__init__("localization", .30)
        for key, default in {"circuit": "technical_v1", "full_circuit": False,
                             "sector_start_m": 0., "sector_length_m": 12.}.items():
            self.declare_parameter(key, default)
        config = json.loads((ROOT / "configs/project2/navigation.json").read_text())
        circuit = load_circuit(self.param("circuit"))
        sector = None if self.param("full_circuit") else (self.param("sector_start_m"), self.param("sector_length_m"))
        course = circuit.course(sector=sector)
        x, y = course.ref.xy[0]
        self.initial = [x, y, course.ref.yaw[0]]
        self.bounds = [x-12, x+12, y-12, y+12]
        self.resolution = config["grid_m"]
        self.lidar = self.param("frame_prefix") + "lidar_link"
        self.matcher = WallMatcher([barrier.inner for barrier in circuit_barriers(circuit)])
        self.native_inputs()
        self.watermark_streams += ("scan",)
        self.subscribe("scan", LaserScan, "/scan")
        self.first_scan_ns = -1
        self.create_subscription(LaserScan, INITIAL["scan"], self.receive_first_scan, LATCHED)
        self.create_subscription(Odometry, "/wheel/odometry", self.receive_raw, 50)
        self.pub = self.create_publisher(Odometry, "/odometry/filtered", 20)
        self.map_pub = self.create_publisher(OccupancyGrid, "/map", 5)
        self.cloud_pub = self.create_publisher(PointCloud2, "/perception/lidar/occupied_cells", 5)
        self.broadcaster = TransformBroadcaster(self)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.lidar_transform = None
        self.raw_history = {}
        self.on_epoch()

    def on_epoch(self):
        self.ekf = Filter(self.initial)
        self.grid = RollingGrid(self.bounds, self.resolution)
        self.latest_native = None
        self.sample = None
        self.raw_history = {ns: pose for ns, pose in self.raw_history.items()
                            if self.epoch is None or ns >= self.epoch}
        self.pending_tf = {}
        self.scan_ns = None
        self.blocked = False

    def ready(self):
        if not super().ready() or self.radius is None:
            return False
        if self.lidar_transform is None:
            try:
                self.lidar_transform = self.tf_buffer.lookup_transform(self.base, self.lidar, Time()).transform
            except TransformException:
                return False
        return self.latest_native is not None or (
            self.has_epoch_native() and self.first_scan_ns >= self.epoch
        )

    def receive_first_scan(self, message):
        self.first_scan_ns = max(self.first_scan_ns, nanoseconds(message.header.stamp))
        self.receive("scan", message)

    def receive_raw(self, message):
        ns = nanoseconds(message.header.stamp)
        self.count("received_raw")
        if self.now_ns >= 0:
            self.metric("arrival_age_raw_ms", (self.now_ns - ns) / 1e6)
        if message.header.frame_id != self.odom_frame or message.child_frame_id != self.base:
            self.count("dropped_raw_frame")
            return
        pose = xy_yaw(message)
        if not np.isfinite(pose).all() or (self.epoch is not None and ns < self.epoch):
            self.count("dropped_raw_pose")
            return
        self.raw_history[ns] = pose
        for key in [key for key in self.raw_history if key < self.now_ns - 10 * NANOSECONDS]:
            del self.raw_history[key]
        self.flush_tf()

    def raw_pose(self, ns, stamps):
        if ns in self.raw_history:
            return self.raw_history[ns]
        index = bisect_left(stamps, ns)
        if not 0 < index < len(stamps):
            return None
        prior_ns, following = stamps[index - 1:index + 1]
        if following - prior_ns > self.max_gap_ns:
            return None
        prior = self.raw_history[prior_ns]
        delta = self.raw_history[following] - prior
        delta[2] = wrap(delta[2])
        return prior + delta * ((ns - prior_ns) / (following - prior_ns))

    def flush_tf(self):
        stamps = sorted(self.raw_history)
        for ns in sorted(self.pending_tf):
            raw = self.raw_pose(ns, stamps)
            if raw is None:
                if self.now_ns - ns <= 3 * NANOSECONDS:
                    break
                self.count("missing_raw_pose")
                del self.pending_tf[ns]
                continue
            pose = self.pending_tf.pop(ns)
            heading = wrap(pose[2] - raw[2])
            xy = pose[:2] - rot(heading) @ raw[:2]
            self.broadcaster.sendTransform(tf(ns, self.map_frame, self.odom_frame, [*xy, heading]))
            self.metric("tf_age_ms", (self.now_ns - ns) / 1e6)

    def observe_scan(self, ns, message):
        if self.scan_ns is not None:
            self.count("missing_scan_slots", max(0, round((ns - self.scan_ns) / 200_000_000) - 1))
        self.scan_ns = ns
        if self.latest_native is None or ns - self.latest_native > self.max_gap_ns:
            self.count("dropped_scan_without_native")
            return False
        time = (ns - self.epoch) / NANOSECONDS
        if message.header.frame_id != self.lidar:
            self.count("dropped_scan_geometry")
            return False
        try:
            scan = scan_from_message(message, time, self.lidar_transform)
        except ValueError:
            self.count("dropped_scan_geometry")
            return False
        if self.ekf.t < time:
            # Off-grid scan prediction uses the last available IMU/steer input.
            # It does not execute another velocity measurement update.
            self.ekf.predict(time, np.clip(self.sample.acceleration, -2, 2), self.sample.steering)
            self.count("off_native_scan")
        self.grid.recenter(self.ekf.x[:2])
        points = scan.rear_points()[scan.valid, :2]
        start = perf_counter_ns()
        info = correct_wall(self.ekf, self.matcher, scan, points)
        self.metric("wall_matching_ms", (perf_counter_ns() - start) / 1e6)
        self.metric("wall_observable_rank", info["rank"])
        self.count("wall_" + info["reason"])
        self.grid.integrate(scan, self.ekf.x)
        if self.trace_file:
            self.trace(ns, "scan", time=scan.time, directions=scan.directions.tolist(),
                       ranges=np.where(scan.valid, scan.ranges, 0).tolist(), valid=scan.valid.tolist(),
                       free=scan.free.tolist(), origin=scan.origin.tolist(), basis=scan.basis.tolist(),
                       maximum=scan.maximum, reason=info["reason"])
        self.map_pub.publish(grid_message(self.grid, ns, self.epoch, self.map_frame))
        self.cloud_pub.publish(occupied_cloud(self.grid, ns, self.map_frame))
        self.count("processed_scan")
        return True

    def process(self, ns, bucket):
        if self.blocked:
            return
        sample = self.native(ns, bucket)
        if sample is not None:
            if self.latest_native is None:
                if ns != self.epoch:
                    self.count("surveyed_epoch_sample_missing")
                    self.blocked = True
                    return
            else:
                gap = ns - self.latest_native
                self.count("missing_native_slots", max(0, round(gap / 100_000_000) - 1))
                if gap > self.max_gap_ns:
                    self.count("gap_requires_epoch")
                    self.blocked = True
                    return
            observe_native(self.ekf, sample, self.sample.steering if self.sample else 0.)
            if self.trace_file:
                self.trace(ns, "native", sample=asdict(sample))
            self.latest_native, self.sample = ns, sample
            self.count("processed_native")
        fused = "scan" in bucket and self.observe_scan(ns, bucket["scan"])
        if sample is None and not fused:
            return
        for _, name, _, accepted in self.ekf.innovations:
            self.count(f"{name}_{'accepted' if accepted else 'rejected'}")
        self.ekf.innovations.clear()
        self.pending_tf[ns] = self.ekf.x[:3].copy()
        self.flush_tf()
        twist = twist_sample(self.sample)
        twist[0] = self.ekf.x[3]
        twist_cov = twist_covariance()
        twist_cov[0, 0] = self.ekf.P[3, 3]
        self.pub.publish(odometry(ns, self.map_frame, self.base, self.ekf.x[:3], self.ekf.P[:3, :3],
                                  twist, twist_cov))
        self.timing("filtered_publish", ns)


def main(args=None):
    spin(Localization, args)
