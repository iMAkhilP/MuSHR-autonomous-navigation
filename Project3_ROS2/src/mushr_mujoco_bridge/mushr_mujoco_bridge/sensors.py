"""Convert the standalone instruments into ROS messages and static TF."""
import numpy as np
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped, Vector3Stamped
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, LaserScan, PointCloud2, PointField
from std_msgs.msg import Header
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

STEERING_JOINTS = (
    "buddy_steering_wheel",
    "buddy_wheel_fl_steering",
    "buddy_wheel_fr_steering",
)
NANOSECONDS = 1_000_000_000


def stamp(ns):
    seconds, nanos = divmod(ns, NANOSECONDS)
    return Time(sec=seconds, nanosec=nanos)


def header(ns, frame):
    return Header(stamp=stamp(ns), frame_id=frame)


def covariance(std):
    variance = float(std) ** 2
    return [variance, 0., 0., 0., variance, 0., 0., 0., variance]


class Sensors:
    def __init__(self, node, plant, instruments):
        self.plant = plant
        self.calibration = instruments.calibration()
        self.settings = instruments.c
        prefix = node.param("frame_prefix")
        self.base, self.imu, self.lidar, self.optical = (
            prefix + name for name in ("base_link", "imu_link", "lidar_link", "camera_optical_frame")
        )
        self.joints = (*plant.wheel_names, *STEERING_JOINTS)
        self.joint_pub = self.publisher(node, JointState, "publish_joints", "joint_topic")
        self.imu_pub = self.publisher(node, Imu, "publish_imu", "imu_topic")
        self.velocity_pub = self.publisher(node, Vector3Stamped, "publish_velocimeter", "velocity_topic")
        self.scan_pub = self.publisher(node, LaserScan, "publish_scan", "scan_topic")
        self.cloud_pub = self.publisher(node, PointCloud2, "publish_points", "cloud_topic")
        self.image_pub = self.publisher(node, Image, "publish_camera", "image_topic")
        self.info_pub = self.publisher(node, CameraInfo, "publish_camera_info", "camera_info_topic")
        # Best-effort streams can lose their first packet even after discovery.
        # Retain exactly the first acquired sample per epoch for surveyed startup.
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        prefix = "/mushr/initial"
        self.initial_joint = node.create_publisher(JointState, prefix + "/joint_states", latched) if self.joint_pub else None
        self.initial_imu = node.create_publisher(Imu, prefix + "/imu", latched) if self.imu_pub else None
        self.initial_velocity = (
            node.create_publisher(Vector3Stamped, prefix + "/velocity", latched) if self.velocity_pub else None
        )
        self.initial_scan = node.create_publisher(LaserScan, prefix + "/scan", latched) if self.scan_pub else None
        if node.param("publish_tf"):
            self.broadcaster = StaticTransformBroadcaster(node)
            self.broadcaster.sendTransform(self.transforms())

    @staticmethod
    def publisher(node, kind, enabled, topic):
        if node.param(enabled):
            qos = QoSProfile(depth=50) if node.param("reliable_sensors") else qos_profile_sensor_data
            return node.create_publisher(kind, node.param(topic), qos)
        return None

    def transforms(self):
        model = self.plant.model
        rear = (model.body("buddy_wheel_bl").pos + model.body("buddy_wheel_br").pos) / 2
        rear[2] = 0.
        cal = self.calibration
        imu_rotation = Rotation.from_quat(cal["imu_body_quat_wxyz"], scalar_first=True)
        lidar_rotation = Rotation.from_matrix(cal["lidar_axes"])
        camera_rotation = Rotation.from_quat(cal["camera_body_quat_wxyz"], scalar_first=True)
        optical_rotation = camera_rotation * Rotation.from_rotvec([np.pi, 0., 0.])
        offsets = (
            (self.imu, np.asarray(cal["imu_body_xyz"]) - rear, imu_rotation),
            (self.lidar, np.asarray(self.settings.mount) - rear, lidar_rotation),
            (self.optical, np.asarray(cal["camera_body_xyz"]) - rear, optical_rotation),
        )
        transforms = []
        for child, xyz, rotation in offsets:
            transform = TransformStamped(header=header(0, self.base), child_frame_id=child)
            translation = transform.transform.translation
            translation.x, translation.y, translation.z = map(float, xyz)
            quaternion = transform.transform.rotation
            quaternion.x, quaternion.y, quaternion.z, quaternion.w = map(float, rotation.as_quat())
            transforms.append(transform)
        return transforms

    def native(self, readings, epoch_ns, initial=False):
        ns = epoch_ns + round(readings["gyro"].time * NANOSECONDS)
        if self.velocity_pub:
            msg = Vector3Stamped(header=header(ns, self.imu))
            msg.vector.x, msg.vector.y, msg.vector.z = map(float, readings["velocimeter"].values)
            self.velocity_pub.publish(msg)
            if initial:
                self.initial_velocity.publish(msg)
        if self.joint_pub:
            data = self.plant.data
            positions = [float(data.joint(name).qpos[0]) for name in self.joints]
            positions[len(self.plant.wheel_names)] = float(readings["steering"].values[0])
            velocities = readings["wheels"].values.tolist() + [
                float(data.joint(name).qvel[0]) for name in STEERING_JOINTS
            ]
            msg = JointState(
                header=header(ns, self.base), name=list(self.joints),
                position=positions, velocity=velocities,
            )
            self.joint_pub.publish(msg)
            if initial:
                self.initial_joint.publish(msg)
        if self.imu_pub:
            gyro, accel = readings["gyro"], readings["accelerometer"]
            msg = Imu(header=header(ns, self.imu))
            msg.orientation.w = 1.
            msg.orientation_covariance[0] = -1.
            msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = map(float, gyro.values)
            msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = map(float, accel.values)
            msg.angular_velocity_covariance = covariance(gyro.std)
            msg.linear_acceleration_covariance = covariance(accel.std)
            self.imu_pub.publish(msg)
            if initial:
                self.initial_imu.publish(msg)

    def scan(self, observation, epoch_ns, initial=False):
        ns = epoch_ns + round(observation.time * NANOSECONDS)
        fov = np.deg2rad(self.settings.horizontal_fov)
        count = len(observation.ranges)
        increment = fov / count
        ranges = np.where(observation.valid, observation.ranges,
                          np.where(observation.free, np.inf, np.nan))
        msg = LaserScan(
            header=header(ns, self.lidar), angle_min=-fov / 2.,
            angle_max=-fov / 2. + (count - 1) * increment, angle_increment=increment,
            scan_time=1. / self.settings.scan_hz, time_increment=0.,
            range_min=self.settings.minimum, range_max=self.settings.maximum,
            ranges=ranges.tolist(),
        )
        self.scan_pub.publish(msg)
        if initial:
            self.initial_scan.publish(msg)

    def cloud(self, observation, epoch_ns):
        ns = epoch_ns + round(observation.time * NANOSECONDS)
        valid = observation.valid
        xyz = np.asarray(observation.directions[valid] * observation.ranges[valid, None], dtype="<f4")
        fields = [
            PointField(name=axis, offset=i * 4, datatype=PointField.FLOAT32, count=1)
            for i, axis in enumerate("xyz")
        ]
        self.cloud_pub.publish(PointCloud2(
            header=header(ns, self.lidar), height=1, width=len(xyz), fields=fields,
            is_bigendian=False, point_step=12, row_step=12 * len(xyz), data=xyz.tobytes(), is_dense=True,
        ))

    def camera(self, rgb, ns):
        width, height = self.settings.width, self.settings.height
        camera_header = header(ns, self.optical)
        if self.image_pub:
            self.image_pub.publish(Image(
                header=camera_header, width=width, height=height, encoding="rgb8",
                is_bigendian=0, step=width * 3, data=rgb.tobytes(),
            ))
        if self.info_pub:
            k = np.asarray(self.calibration["K"])
            self.info_pub.publish(CameraInfo(
                header=camera_header, width=width, height=height, distortion_model="plumb_bob",
                d=[0.] * 5, k=k.ravel().tolist(), r=np.eye(3).ravel().tolist(),
                p=np.column_stack((k, np.zeros(3))).ravel().tolist(),
            ))
