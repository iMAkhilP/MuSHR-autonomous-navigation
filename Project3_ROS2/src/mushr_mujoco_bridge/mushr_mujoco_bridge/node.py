"""Single-owner, fixed-step MuJoCo simulation with ROS 2 transport."""
from dataclasses import asdict
import json
import os
from math import isclose, isfinite
from pathlib import Path
from tempfile import mkdtemp
from time import monotonic_ns, time_ns

from ackermann_msgs.msg import AckermannDriveStamped
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PoseStamped
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock as ClockMessage
from std_msgs.msg import Float64, UInt64
from std_srvs.srv import Trigger

from mushr_projects.applications.autonomy import CFG, scene, schedule
from mushr_projects.circuits import load_circuit
from mushr_projects.navigation.circuit import obstacles_for
from mushr_projects.navigation.sensing import Instruments, Settings
from mushr_projects.resources import verify_vendor
from mushr_projects.simulation import Plant
from mushr_projects.simulation.barriers import circuit_barriers
from mushr_projects.visualization.capture import Capture

from .commands import Drive
from .lifecycle import shutdown_request
from .sensors import NANOSECONDS, Sensors, header, stamp

DEFAULTS = {
    "publish_clock": True, "publish_tf": True, "publish_joints": True, "publish_imu": True,
    "publish_scan": True, "publish_points": True, "publish_camera": True, "publish_camera_info": True,
    "circuit": "technical_v1", "full_circuit": False, "sector_start_m": 0., "sector_length_m": 12.,
    "record_physics": False,
    "obstacles": 1, "seed": 11, "duration_s": 0., "real_time_factor": 1.,
    "command_timeout_s": .35, "clock_topic": "/clock", "joint_topic": "/joint_states",
    "imu_topic": "/imu/data", "scan_topic": "/scan", "cloud_topic": "/points",
    "image_topic": "/camera/image_raw", "camera_info_topic": "/camera/camera_info",
    "command_topic": "/drive", "diagnostics_topic": "/mushr/bridge/diagnostics",
    "reset_service": "/mushr/bridge/reset", "frame_prefix": "", "command_log_dir": "",
    "publish_velocimeter": True, "velocity_topic": "/imu/velocity",
    "wheel_radius_topic": "/mushr/wheel_radius", "epoch_topic": "/mushr/sensor_epoch",
    "publish_truth": False, "truth_topic": "/mushr/evaluation/physical_pose",
    "scan_phase_ticks": 0,
    "startup_delay_s": .50, "wait_for_evaluator": False,
    "reliable_sensors": False,
    "command_authority_node": "", "halt_on_zero_speed": False,
}


def make_plant(circuit_name, sector, obstacle_count, seed):
    if not 0 <= obstacle_count <= 3:
        raise ValueError("obstacles must be between 0 and 3")
    barriers = ()
    boxes = []
    pose = (0., 0., 0.)
    if circuit_name:
        circuit = load_circuit(circuit_name)
        course = circuit.course(sector=sector)
        barriers = circuit_barriers(circuit)
        obstacles = obstacles_for(course, obstacle_count, seed) if obstacle_count else []
        boxes = scene({"walls": []}, {"objects": obstacles})
        pose = (*course.ref.xy[0], course.ref.yaw[0])
    elif obstacle_count:
        raise ValueError("Obstacle placement requires a circuit")
    plant = Plant(boxes, barriers=barriers)
    plant.reset(*pose)
    return plant, pose


def json_record(stream, fields):
    safe = {key: value if not isinstance(value, float) or isfinite(value) else str(value)
            for key, value in fields.items()}
    stream.write(json.dumps(safe, allow_nan=False) + "\n")


class Bridge(Node):
    def __init__(self):
        super().__init__("mushr_mujoco_bridge")
        for name, value in DEFAULTS.items():
            self.declare_parameter(name, value, ParameterDescriptor(read_only=True))
        verify_vendor()
        config = json.loads(CFG.read_text())
        self.settings = Settings(**config["sensors"])
        self.seed = self.param("seed")
        sector = None if self.param("full_circuit") else (self.param("sector_start_m"), self.param("sector_length_m"))
        self.plant, self.pose = make_plant(
            self.param("circuit"), sector,
            self.param("obstacles"), self.seed,
        )
        self.dt_ns = round(self.plant.dt * NANOSECONDS)
        self.control_ticks = schedule(config["control_hz"], self.plant.dt)
        self.sensor_ticks = {
            channel: schedule(getattr(self.settings, channel + "_hz"), self.plant.dt)
            for channel in ("native", "scan", "cloud", "camera")
        }
        self.scan_phase = self.param("scan_phase_ticks")
        if not 0 <= self.scan_phase < self.sensor_ticks["scan"]:
            raise ValueError("scan_phase_ticks must be within one scan cycle")
        duration = self.param("duration_s")
        factor = self.param("real_time_factor")
        timeout = self.param("command_timeout_s")
        delay = self.param("startup_delay_s")
        if not isfinite(duration) or duration < 0:
            raise ValueError("duration_s must be finite and nonnegative")
        self.duration_ticks = round(duration / self.plant.dt)
        if not isclose(duration, self.duration_ticks * self.plant.dt, abs_tol=1e-9):
            raise ValueError("duration_s must align with the physics timestep")
        if not isfinite(factor) or factor <= 0 or self.dt_ns / factor < 1:
            raise ValueError("real_time_factor must give a positive steady timer period")
        if not isfinite(timeout) or timeout < self.plant.dt:
            raise ValueError("command_timeout_s must be at least one physics tick")
        if not isfinite(delay) or delay < 0:
            raise ValueError("startup_delay_s must be finite and nonnegative")
        self.timeout_ns = round(timeout * NANOSECONDS)

        self.total_tick = self.local_tick = self.epoch_ns = 0
        self.last_stamp_ns = -1
        self.sequence = 0
        self.active = None
        self.mode = "waiting_for_command"
        self.done = False
        self.session_start_ns = monotonic_ns()
        self.drive_id = self.plant.model.actuator("buddy_throttle_velocity").id
        self.steering_id = self.plant.model.actuator("buddy_steering_pos").id
        self.instruments = Instruments(self.plant, self.seed, self.settings)
        self.sensors = Sensors(self, self.plant, self.instruments)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.radius_pub = self.create_publisher(Float64, self.param("wheel_radius_topic"), latched)
        self.radius_pub.publish(Float64(data=self.plant.wheel_radius))
        self.epoch_pub = self.create_publisher(UInt64, self.param("epoch_topic"), latched)
        self.epoch_pub.publish(UInt64(data=self.epoch_ns))
        self.truth_pub = (
            self.create_publisher(PoseStamped, self.param("truth_topic"), 10)
            if self.param("publish_truth") else None
        )
        self.evaluation_contacts = set()
        self.wait_for_evaluator = self.param("wait_for_evaluator")
        self.waiting_for_start = self.wait_for_evaluator
        if self.wait_for_evaluator and not self.param("publish_clock"):
            raise ValueError("Evaluator start requires clock publication")
        if self.wait_for_evaluator:
            self.create_service(Trigger, "~/start", self.start_evaluation)
        if self.param("publish_clock"):
            reliability = ReliabilityPolicy.RELIABLE if self.wait_for_evaluator else ReliabilityPolicy.BEST_EFFORT
            clock_qos = QoSProfile(depth=1, reliability=reliability,
                                   durability=DurabilityPolicy.VOLATILE)
            self.clock_pub = self.create_publisher(ClockMessage, self.param("clock_topic"), clock_qos)
        else:
            self.clock_pub = None
        self.diagnostics = self.create_publisher(DiagnosticArray, self.param("diagnostics_topic"), 10)
        self.create_subscription(AckermannDriveStamped, self.param("command_topic"), self.receive, 1)
        self.create_service(Trigger, self.param("reset_service"), self.reset)
        default_log_dir = Path(os.environ.get("MUSHR_OUTPUT_DIR", "outputs")) / "bridge"
        parent = Path(self.param("command_log_dir") or default_log_dir).expanduser()
        parent.mkdir(parents=True, exist_ok=True)
        self.log_dir = Path(mkdtemp(prefix="run_", dir=parent))
        self.capture = Capture() if self.param("record_physics") else None
        self.tick_log = (self.log_dir / "physics_timing.jsonl").open("w", encoding="utf-8") if self.capture else None
        self.begin_capture()
        self.received_log = (self.log_dir / "received.jsonl").open("w", encoding="utf-8", buffering=1)
        self.applied_log = (self.log_dir / "applied.jsonl").open("w", encoding="utf-8", buffering=1)
        self.start_at_ns = monotonic_ns() + round(delay * NANOSECONDS)
        self.timer = self.create_timer(self.plant.dt / factor, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(f"Physics step {self.plant.dt:.2f} s, command audit {self.log_dir}")

    def param(self, name):
        return self.get_parameter(name).value

    def begin_capture(self):
        if self.capture is not None:
            self.capture.metadata.update(boxes=[asdict(box) for box in self.plant.boxes],
                                         barriers=[asdict(loop) for loop in self.plant.barriers],
                                         calibration=self.instruments.calibration(), epoch_ns=self.epoch_ns,
                                         seed=self.seed, application="ros_navigation")
            self.capture.record_physics(self.plant)

    def save_capture(self):
        if self.capture is not None:
            directory = self.log_dir / f"physics_{self.epoch_ns}"
            directory.mkdir()
            self.capture.save(directory)

    @property
    def sim_ns(self):
        return self.total_tick * self.dt_ns

    @property
    def speed_target(self):
        return float(self.plant.data.ctrl[self.drive_id]) * self.plant.wheel_radius / self.plant.gear

    def receive(self, message, metadata):
        self.sequence += 1
        wall_now = time_ns()
        steady_now = monotonic_ns()
        middleware_received = metadata["received_timestamp"]
        queue_ns = max(0, wall_now - middleware_received) if middleware_received > 0 else None
        drive = Drive.from_message(message, steady_now - (queue_ns or 0), self.sequence)
        reason = drive.invalid_reason(self.sim_ns, self.epoch_ns, self.last_stamp_ns, self.timeout_ns)
        if queue_ns is not None and queue_ns >= self.timeout_ns:
            reason = "queued_too_long"
        elif message.header.stamp.nanosec >= NANOSECONDS:
            reason = "invalid_stamp"
        elif message.header.frame_id not in ("", self.sensors.base):
            reason = "unexpected_frame"
        elif not self.authorized():
            reason = "command_authority"
        fields = asdict(drive)
        fields["received_ns"] -= self.session_start_ns
        json_record(self.received_log, {**fields, "sim_ns": self.sim_ns, "dds_queue_ns": queue_ns,
                                       "dds_receive_system_ns": middleware_received,
                                       "dds_source_system_ns": metadata["source_timestamp"],
                                       "callback_system_ns": wall_now,
                                       "wall_monotonic_ns": steady_now,
                                       "accepted": not reason, "reason": reason})
        if reason:
            self.halt("rejected_" + reason)
            return
        self.last_stamp_ns = drive.stamp_ns
        self.active = drive

    def authorized(self):
        expected = self.param("command_authority_node")
        if not expected:
            return True
        publishers = self.get_publishers_info_by_topic(self.param("command_topic"))
        return len(publishers) == 1 and publishers[0].node_name == expected

    def audit_applied(self, acceleration=0., requested_target=None):
        drive = self.active
        wall_ns = monotonic_ns() - self.session_start_ns
        evidence = {}
        if self.truth_pub:
            self.plant.clearance()
            evidence = {
                "evaluation_contacts_seen": sorted(self.evaluation_contacts),
                "evaluation_min_barrier_clearance_m": (
                    self.plant.min_barrier_distance if isfinite(self.plant.min_barrier_distance) else None),
                "evaluation_min_obstacle_clearance_m": (
                    self.plant.min_obstacle_distance if isfinite(self.plant.min_obstacle_distance) else None),
            }
        json_record(self.applied_log, {**evidence,
            "sim_ns": self.sim_ns, "wall_ns": wall_ns, "wall_monotonic_ns": wall_ns + self.session_start_ns,
            "epoch_ns": self.epoch_ns,
            "state": self.mode, "sequence": drive.sequence if drive else None,
            "stamp_ns": drive.stamp_ns if drive else None,
            "acceleration_mps2": acceleration, "requested_target_mps": requested_target,
            "speed_target_mps": self.speed_target,
            "tendon_ctrl": float(self.plant.data.ctrl[self.drive_id]),
            "steering_ctrl_rad": float(self.plant.data.ctrl[self.steering_id]),
            "evaluation_physical_speed_mps": float(self.plant.state().tracking[2]),
        })

    def halt(self, mode):
        self.active = None
        self.plant.halt()
        if mode != self.mode:
            self.mode = mode
            self.audit_applied()

    def control(self):
        drive = self.active
        if drive and drive.expired(self.sim_ns, monotonic_ns(), self.timeout_ns):
            self.halt("watchdog")
        if self.local_tick % self.control_ticks:
            return
        if self.active and not self.authorized():
            self.halt("command_authority")
        if self.active and self.param("halt_on_zero_speed") and self.active.speed == 0.:
            self.plant.halt()
            self.mode = "commanded_stop"
            self.audit_applied(requested_target=0.)
        elif self.active:
            period = self.control_ticks * self.plant.dt
            steering = float(self.plant.data.ctrl[self.steering_id])
            acceleration, requested_target = self.active.apply(self.plant, period, self.speed_target, steering)
            self.mode = "drive"
            self.audit_applied(acceleration, requested_target)
        else:
            self.audit_applied()
        status = DiagnosticStatus(
            name="mushr_mujoco_bridge/command", hardware_id="mushr_nano_mujoco",
            level=DiagnosticStatus.OK if self.mode in ("drive", "commanded_stop") else DiagnosticStatus.WARN,
            message=self.mode,
            values=[KeyValue(key="speed_target_mps", value=str(self.speed_target)),
                    KeyValue(key="physics_tick", value=str(self.total_tick)),
                    KeyValue(key="epoch_ns", value=str(self.epoch_ns))],
        )
        self.diagnostics.publish(DiagnosticArray(
            header=header(self.sim_ns, self.sensors.base), status=[status],
        ))

    def start_evaluation(self, request, response):
        self.waiting_for_start = False
        response.success = True
        return response

    def tick(self):
        if self.waiting_for_start:
            self.clock_pub.publish(ClockMessage(clock=stamp(self.sim_ns)))
            return
        if self.total_tick == 0 and monotonic_ns() < self.start_at_ns:
            return
        start = monotonic_ns() if self.tick_log else 0
        if self.clock_pub:
            self.clock_pub.publish(ClockMessage(clock=stamp(self.sim_ns)))
        n = self.local_tick
        s, i = self.sensors, self.instruments
        if n % self.sensor_ticks["native"] == 0:
            if s.joint_pub or s.imu_pub or s.velocity_pub:
                s.native(i.native(), self.epoch_ns, initial=n == 0)
            if self.truth_pub:
                state = self.plant.state()
                msg = PoseStamped(header=header(self.sim_ns, "map"))
                msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = map(float, state.rear)
                q = msg.pose.orientation
                q.w, q.x, q.y, q.z = map(float, state.quat)
                self.truth_pub.publish(msg)
        if s.scan_pub and n % self.sensor_ticks["scan"] == self.scan_phase:
            s.scan(i.scan(), self.epoch_ns, initial=n == self.scan_phase)
        camera_start = monotonic_ns() if self.tick_log else 0
        if (s.image_pub or s.info_pub) and n % self.sensor_ticks["camera"] == 0:
            s.camera(i.camera_rgb() if s.image_pub else None, self.sim_ns)
        camera_end = monotonic_ns() if self.tick_log else 0
        if s.cloud_pub and n % self.sensor_ticks["cloud"] == 0:
            s.cloud(i.scan(cloud=True), self.epoch_ns)
        if self.duration_ticks and self.total_tick >= self.duration_ticks:
            if self.wait_for_evaluator and not self.clock_pub.wait_for_all_acked(Duration(seconds=.5)):
                self.get_logger().warn("Final simulation clock was not acknowledged")
            self.done = True
            self.timer.cancel()
            return
        self.control()
        step_start = monotonic_ns() if self.tick_log else 0
        self.plant.step()
        step_end = monotonic_ns() if self.tick_log else 0
        if self.capture is not None:
            self.capture.record_physics(self.plant)
        if self.truth_pub:
            self.evaluation_contacts.update(self.plant.contacts())
        if self.tick_log:
            json_record(self.tick_log, {"sim_ns": self.sim_ns, "wall_ns": start,
                "pre_camera_ns": camera_start-start, "camera_ns": camera_end-camera_start,
                "cloud_control_ns": step_start-camera_end, "physics_ns": step_end-step_start,
                "callback_ns": monotonic_ns()-start})
        self.local_tick += 1
        self.total_tick += 1
        if round(self.plant.data.time * NANOSECONDS) != self.local_tick * self.dt_ns:
            raise RuntimeError("MuJoCo time diverged from the fixed-step simulation clock")

    def reset(self, request, response):
        if self.local_tick:
            self.save_capture()
        self.instruments.close()
        self.plant.reset(*self.pose)
        self.evaluation_contacts.clear()
        self.instruments = Instruments(self.plant, self.seed, self.settings)
        self.epoch_ns = self.sim_ns
        self.epoch_pub.publish(UInt64(data=self.epoch_ns))
        self.local_tick = 0
        if self.capture is not None:
            self.capture = Capture()
            self.begin_capture()
        self.last_stamp_ns = self.epoch_ns - 1
        self.halt("reset")
        response.success = True
        response.message = f"Plant reset at bridge clock {self.sim_ns} ns"
        return response

    def close(self):
        self.halt("shutdown")
        self.save_capture()
        if self.tick_log:
            self.tick_log.close()
        self.instruments.close()
        self.received_log.close()
        self.applied_log.close()


def main(args=None):
    with shutdown_request() as stopping:
        rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
        node = None
        executor = SingleThreadedExecutor()
        try:
            node = Bridge()
            executor.add_node(node)
            while not stopping() and not node.done and rclpy.ok():
                executor.spin_once(timeout_sec=.1)
        except ExternalShutdownException:
            pass
        finally:
            executor.shutdown()
            if node is not None:
                node.close()
                executor.remove_node(node)
                node.destroy_node()
            rclpy.try_shutdown()
