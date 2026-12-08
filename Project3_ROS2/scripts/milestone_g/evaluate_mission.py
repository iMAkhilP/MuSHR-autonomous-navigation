"""Record and evaluate the closed-circuit ROS launch on an isolated DDS domain."""
import argparse
from collections import Counter
import json
import os
from pathlib import Path
import platform
import signal
import struct
import subprocess
from tempfile import mkdtemp
from time import monotonic, monotonic_ns

from ackermann_msgs.msg import AckermannDriveStamped
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped, Vector3Stamped
import mujoco
from nav_msgs.msg import OccupancyGrid, Odometry, Path as RosPath
import numpy as np
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, LaserScan, PointCloud2
from std_msgs.msg import UInt64
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener
from tf2_msgs.msg import TFMessage
from vision_msgs.msg import Detection2DArray
import yaml

from evaluation_common import NANO, OUTPUT_ROOT, ROOT, mission_results_path, rows
from mushr_localization.transport import LATCHED, nanoseconds, xy_yaw, yaw
from mushr_projects.applications.tracking import errors
from mushr_projects.circuits import load_circuit
from mushr_projects.control.reference import wrap
from mushr_projects.navigation.mission import at_goal
from mushr_projects.visualization.replay import load_replay, restore, restore_between

STREAMS = {
    "/joint_states": JointState, "/imu/data": Imu, "/imu/velocity": Vector3Stamped,
    "/scan": LaserScan, "/points": PointCloud2, "/camera/image_raw": Image,
    "/camera/camera_info": CameraInfo, "/odometry/filtered": Odometry,
    "/wheel/odometry": Odometry, "/map": OccupancyGrid,
    "/perception/lidar/occupied_cells": PointCloud2,
    "/perception/camera/detections": Detection2DArray, "/drive": AckermannDriveStamped,
    "/mushr/autonomy/plan": RosPath, "/mushr/autonomy/goal": PoseStamped,
    "/mushr/autonomy/reference_horizon": RosPath, "/mushr/autonomy/prediction": RosPath,
    "/mushr/autonomy/events": DiagnosticArray, "/mushr/autonomy/status": DiagnosticArray,
    "/mushr/bridge/diagnostics": DiagnosticArray,
    "/mushr/localization/diagnostics": DiagnosticArray,
    "/mushr/wheel_odometry/diagnostics": DiagnosticArray,
    "/mushr/rgb_perception/diagnostics": DiagnosticArray,
    "/tf": TFMessage, "/tf_static": TFMessage,
}


def stats(values):
    return dict(n=len(values), mean=float(np.mean(values)), p95=float(np.percentile(values, 95)),
                max=float(max(values))) if len(values) else None


def rmse(values):
    return float(np.sqrt(np.mean(np.square(values))))


def processes(pid):
    info = {}
    pending = [pid]
    while pending:
        pid = pending.pop()
        try:
            proc = Path("/proc") / str(pid)
            fields = (proc / "stat").read_text().split(") ", 1)[1].split()
            pending.extend(map(int, (proc / f"task/{pid}/children").read_text().split()))
            info[pid] = dict(cpu_ticks=int(fields[11])+int(fields[12]), rss_pages=int(fields[21]),
                             name=(proc/"cmdline").read_bytes().split(b"\0")[1].decode(errors="replace"))
        except (OSError, IndexError):
            continue
    return info


def analyze(folder, mode, truth, estimates, clocks, graph, observed):
    config = load_circuit()
    reference = config.course().ref
    trace = rows(folder/"autonomy.jsonl")
    decisions = [r for r in trace if "decision_ns" in r]
    projected = [r for r in decisions if r.get("prediction_available")]
    events = [r for r in trace if "event" in r]
    run = next(folder.glob("run_*"))
    applied, received = rows(run/"applied.jsonl"), rows(run/"received.jsonl")
    commands = {r["decision_ns"]: r for r in projected if r["drive"]}
    rx = {r["stamp_ns"]: r for r in received if r["accepted"]}
    first_apply = {}
    for row in applied:
        if row["state"] == "drive" and row["stamp_ns"] in commands:
            first_apply.setdefault(row["stamp_ns"], row)
    finish = next((r["decision_ns"] for r in decisions if r["status"] == "finished"), None)
    comparison_end = finish if finish is not None else max(truth)
    track, index = [], 0
    for ns, (pose, _) in sorted(truth.items()):
        index = reference.nearest(pose, index)
        cte, heading, _, _ = errors([*pose[:2], 0., pose[2]], reference, index)
        if ns <= comparison_end:
            track.append((cte, heading))
    final, _ = truth[max(truth)]
    final_error = float(np.linalg.norm(final[:2]-reference.xy[-1]))
    terminal_yaw_error = abs(float(wrap(final[2]-reference.yaw[-1])))
    plant, states = load_replay(run/"physics_0")
    restore(plant, states, 0)
    restore_between(plant, states, 0, states["time"][0] + .005)
    assert np.isclose(plant.data.time, states["time"][0]+.005)
    final_second = []
    for i in np.flatnonzero(states["time"] >= states["time"][-1]-1.):
        restore(plant, states, i)
        physical = plant.state()
        final_second.append([*physical.rear_velocity[:2], physical.omega[2]])
    held_speed, held_lateral, held_yaw_rate = np.max(np.abs(final_second), axis=0)
    drive_id = plant.model.actuator("buddy_throttle_velocity").id
    steer_id = plant.model.actuator("buddy_steering_pos").id
    assert len(plant._edges) and len(plant._objects)
    collider_types = plant.model.geom_contype[plant._colliders]
    collider_affinities = plant.model.geom_conaffinity[plant._colliders]
    for name in (*plant._objects, *[plant._geometry[i] for i in plant._edges]):
        geom = plant.model.geom(name)
        assert np.any((geom.contype[0] & collider_affinities) | (geom.conaffinity[0] & collider_types)), name
    # ros observations are recorded separately. The physics file is for evaluation and replay.
    contacts = sorted({c for r in applied for c in r["evaluation_contacts_seen"]})
    accepted = []
    for r in rows(folder/"localization.jsonl"):
        if r["kind"] == "scan":
            accepted.append(r["reason"])
    stream_timing = rows(folder/"localization_timing.jsonl")
    arrival = {r["source_ns"]:r for r in stream_timing if r["kind"] == "arrival_imu"}
    publish = {r["source_ns"]:r for r in stream_timing if r["kind"] == "filtered_publish"}
    truth_stamps = sorted(truth)
    truth_samples = np.array([truth[ns][0] for ns in truth_stamps])
    raw, filtered = {}, {}
    for topic, target in (("/wheel/odometry", raw), ("/odometry/filtered", filtered)):
        messages = estimates[topic]
        common = sorted(truth.keys() & messages.keys())
        if not common:
            continue
        pose = np.array([messages[ns][0] for ns in common])
        witness = np.array([truth[ns][0] for ns in common])
        if target is raw:
            spawn = np.r_[reference.xy[0], reference.yaw[0]]
            c, s = np.cos(spawn[2]), np.sin(spawn[2])
            pose[:, :2] = pose[:, :2] @ np.array([[c, s], [-s, c]]) + spawn[:2]
            pose[:, 2] += spawn[2]
        cov = np.array([messages[ns][1] for ns in common]).reshape(-1,6,6)[:,[0,1,5],:][:,:,[0,1,5]]
        target.update(n=len(common), xy_rmse_m=rmse(np.linalg.norm(pose[:,:2]-witness[:,:2],axis=1)),
                      yaw_rmse_rad=rmse(wrap(pose[:,2]-witness[:,2])),
                      covariance_min_eigenvalue=float(np.linalg.eigvalsh(cov).min()),
                      covariance_asymmetry=float(abs(cov-cov.transpose(0,2,1)).max()))
    projected_errors = [np.linalg.norm(np.asarray(r["projected_state"][:2]) -
                        [np.interp(r["decision_ns"], truth_stamps, truth_samples[:, axis]) for axis in (0, 1)])
                        for r in projected if truth_stamps[0] <= r["decision_ns"] <= truth_stamps[-1]]
    keys = sorted(publish.keys() & arrival.keys())
    age = [r["state_age_ns"]/1e6 for r in projected]
    quarter_age = [stats([r["state_age_ns"]/1e6 for r in projected if
                          q*max(truth)/4 <= r["decision_ns"] < (q+1)*max(truth)/4]) for q in range(4)]
    counts = Counter(r["status"] for r in decisions)
    progress = float(reference.s[index])
    readiness_file = folder / "readiness.json"
    readiness = json.loads(readiness_file.read_text()) if readiness_file.exists() else {}
    first_wall_ns = readiness.get("release_monotonic_ns", clocks[min(clocks)])
    result = dict(mode=mode, target_m=float(reference.s[-1]), progress_m=progress, completed_s=finish/NANO if finish else None,
                  simulated_s=max(clocks)/NANO, elapsed_wall_s=(clocks[max(clocks)]-first_wall_ns)/NANO,
                  contacts=contacts, final_error_m=final_error, terminal_heading_error_rad=terminal_yaw_error,
                  final_second_peak_speed_mps=held_speed, final_second_peak_lateral_mps=held_lateral,
                  final_second_peak_yaw_rate_rad_s=held_yaw_rate,
                  peak_speed_mps=max(abs(r["evaluation_physical_speed_mps"]) for r in applied),
                  clearance_obstacle_m=min(r["evaluation_min_obstacle_clearance_m"] for r in applied),
                  clearance_barrier_m=min(r["evaluation_min_barrier_clearance_m"] for r in applied),
                  authority_publishers_and_truth_subscribers=sorted(graph),
                  events=events, controller_status=counts, missed_slots=sum(r["missed_ticks"] for r in decisions),
                  route_revisions=max((r.get("route_revision",0) for r in decisions),default=0),
                  mpc_wall_ms=stats([r["mpc_wall_ms"] for r in projected]),
                  controller_work_wall_ms=stats([r["work_wall_ms"] for r in projected]),
                  state_age_sim_ms=stats(age), quarter_state_age_sim_ms=quarter_age,
                  projected_xy_rmse_m=rmse(projected_errors) if projected_errors else None,
                  native_arrival_age_sim_ms=stats([(arrival[k]["clock_ns"]-k)/1e6 for k in keys]),
                  source_to_estimate_sim_ms=stats([(publish[k]["clock_ns"]-k)/1e6 for k in keys]),
                  native_callback_to_estimate_wall_ms=stats([(publish[k]["wall_ns"]-arrival[k]["wall_ns"])/1e6 for k in keys]),
                  command_to_receipt_wall_ms=stats([(rx[k]["wall_monotonic_ns"]-commands[k]["command_publish_wall_ns"])/1e6 for k in first_apply]),
                  observation_to_actuator_sim_ms=stats([(r["sim_ns"]-commands[k]["observation_ns"])/1e6 for k,r in first_apply.items()]),
                  decision_to_actuator_sim_ms=stats([(r["sim_ns"]-k)/1e6 for k,r in first_apply.items()]),
                  receipt_to_actuator_sim_ms=stats([(r["sim_ns"]-rx[k]["sim_ns"])/1e6 for k,r in first_apply.items()]),
                  receipt_queue_wall_ms=stats([r["dds_queue_ns"]/1e6 for r in received if r["dds_queue_ns"] is not None]),
                  watchdog_activations=sum(r["state"]=="watchdog" and (i==0 or applied[i-1]["state"]!="watchdog") for i,r in enumerate(applied)),
                  rejected_commands=dict(Counter(r["reason"] for r in received if not r["accepted"])),
                  applied_motion_commands=len(first_apply), requested_motion_commands=len(commands),
                  on_target_ticks=sum(r["sim_ns"]==commands[k]["target_apply_ns"] for k,r in first_apply.items()),
                  peak_actuator_controls={name:float(max(abs(states["ctrl"][:,i]))) for name,i in
                                          (("drive",drive_id),("steering",steer_id))},
                  cte_rmse_m=rmse(np.array(track)[:,0]), cte_max_m=float(max(abs(np.array(track)[:,0]))),
                  heading_rmse_rad=rmse(np.array(track)[:,1]), heading_max_rad=float(max(abs(np.array(track)[:,1]))),
                  raw=raw, filtered=filtered, wall_outcomes=dict(Counter(accepted)), stream_counts=observed,
                  physics_frames=len(states["time"]), barrier_geoms=len(plant._edges))
    clock_gap = np.diff(sorted(clocks))
    result["clock_witness"] = dict(samples=len(clocks), interior_missing=int(np.sum(clock_gap//10_000_000-1)),
                                   maximum_interval_ms=float(max(clock_gap))/1e6)
    result["real_time_factor"] = result["simulated_s"]/result["elapsed_wall_s"]
    result["controller_hz_sim"] = len(decisions)/result["simulated_s"]
    result["applied_target_speed_error_mps"] = stats([abs(r["speed_target_mps"]-commands[k]["speed_target_mps"])
                                                     for k,r in first_apply.items()])
    result["applied_steering_target_error_rad"] = stats([abs(r["steering_ctrl_rad"]-commands[k]["requested_steer"])
                                                         for k,r in first_apply.items()])
    result["physical_minus_drive_target_abs_mps"] = stats([abs(r["evaluation_physical_speed_mps"]-r["speed_target_mps"])
                                                           for r in applied if r["state"]=="drive"])
    result["actuator_limit_samples"] = {
        key:sum(bool(np.isclose(abs(r[key]), limit, atol=1e-5)) for r in applied)
        for key,limit in (("speed_target_mps",1.2),("steering_ctrl_rad",.32),("acceleration_mps2",1.5))}
    timing_path = run/"physics_timing.jsonl"
    if timing_path.exists():
        ticks = rows(timing_path)
        result["bridge_wall_ms"] = {key:stats([r[key]/1e6 for r in ticks if predicate(r)]) for key,predicate in (
            ("callback_ns",lambda r:True),("physics_ns",lambda r:True),
            ("camera_ns",lambda r:r["sim_ns"]%200_000_000==0),
            ("pre_camera_ns",lambda r:r["sim_ns"]%200_000_000==0))}
        result["bridge_wall_ms"]["between_ticks"] = stats(np.diff([r["wall_ns"] for r in ticks])/1e6)
    by_process = {}
    for snapshot in rows(folder/"host.jsonl"):
        if snapshot["clock_ns"]:
            for pid,row in snapshot["processes"].items():
                by_process.setdefault(pid,[]).append((snapshot["wall_s"],row))
    result["process_usage"] = [{"name":samples[-1][1]["name"],
        "cpu_percent_single_core":round(100*(samples[-1][1]["cpu_ticks"]-samples[0][1]["cpu_ticks"])
                                         /os.sysconf("SC_CLK_TCK")/(samples[-1][0]-samples[0][0]),2),
        "rss_mib_first":samples[0][1]["rss_pages"]*os.sysconf("SC_PAGE_SIZE")/2**20,
        "rss_mib_peak":max(r["rss_pages"] for _,r in samples)*os.sysconf("SC_PAGE_SIZE")/2**20,
        "rss_mib_last":samples[-1][1]["rss_pages"]*os.sysconf("SC_PAGE_SIZE")/2**20}
        for samples in by_process.values() if len(samples)>1]
    result["success"] = bool(finish is not None and progress>=reference.s[-1]-.21 and
                             at_goal(np.r_[final,held_speed], np.r_[reference.xy[-1],reference.yaw[-1]],
                                     held_lateral, held_yaw_rate) and
                             not contacts and {"obstructed_bypass","rejoined"} <= {r["event"] for r in events})
    return result


def report(folder, mode, truth, estimates, clocks, graph, observed, tf_results, diagnostics):
    results = analyze(folder,mode,truth,estimates,clocks,graph,observed)
    results["final_pipeline_diagnostics"] = diagnostics
    results["tf_probes"] = dict(available=sum(bool(ok) for _,ok in tf_results), total=len(tf_results))
    mission_results_path(folder).write_text(json.dumps(results,indent=2))
    print(json.dumps(results,indent=2))
    assert graph == {(('autonomy',),('full_circuit_evaluation',))}, graph
    assert results["raw"] and results["filtered"] and results["tf_probes"]["available"] > 0
    assert results["applied_motion_commands"]>0 and results["wall_outcomes"].get("accepted",0)>0
    assert results["contacts"] == []
    if mode == "lap":
        assert results["success"], "Full-circuit acceptance failed"


def reanalyze(folder):
    evidence = np.load(folder/"evaluation.npz")
    truth = {int(ns):(np.array([x,y,heading]),z) for ns,x,y,heading,z in evidence["truth"]}
    clocks = {int(ns):int(wall) for ns,wall in evidence["clock"]}
    graph = {(tuple(publishers),tuple(readers)) for publishers,readers in json.loads((folder/"graph.json").read_text())}
    mode = json.loads((folder/"environment.json").read_text())["mode"]
    estimates = {"/wheel/odometry":{}, "/odometry/filtered":{}}
    observed, diagnostics = Counter(), {}
    directory = folder/"ros_cdr"
    for filename, stream in json.loads((directory/"manifest.json").read_text()).items():
        topic = stream["topic"]
        with (directory/filename).open("rb") as file:
            while prefix := file.read(12):
                _, length = struct.unpack("<QI",prefix)
                observed[topic] += 1
                if topic in estimates:
                    msg = deserialize_message(file.read(length),Odometry)
                    estimates[topic][nanoseconds(msg.header.stamp)] = (xy_yaw(msg),msg.pose.covariance)
                elif topic.endswith("/diagnostics") and topic != "/mushr/bridge/diagnostics":
                    msg = deserialize_message(file.read(length),DiagnosticArray)
                    if msg.status:
                        diagnostics[topic] = {field.key:field.value for field in msg.status[0].values}
                else:
                    file.seek(length,os.SEEK_CUR)
    report(folder,mode,truth,estimates,clocks,graph,observed,evidence["tf"],diagnostics)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("mode", choices=("smoke", "lap", "reanalyze"))
    parser.add_argument("--recording", type=Path)
    parser.add_argument("--output", type=Path, help="New live recording directory below the output root")
    parser.add_argument("--seed", type=int, default=11)
    parser.add_argument("--obstacles", type=int, choices=(1,2,3), default=2)
    parser.add_argument("--require-recorder", action="store_true")
    parser.add_argument("--duration", type=float)
    parser.add_argument("--factor", type=float, default=.5)
    args = parser.parse_args()
    if args.mode == "reanalyze":
        if not args.recording:
            parser.error("reanalyze needs --recording")
        reanalyze(args.recording)
        return
    if args.output is None:
        base = OUTPUT_ROOT / "runs"
        base.mkdir(parents=True, exist_ok=True)
        folder = Path(mkdtemp(prefix=f"{args.mode}_seed{args.seed}_{args.obstacles}_", dir=base))
    else:
        folder = args.output.resolve()
        if folder == OUTPUT_ROOT or not folder.is_relative_to(OUTPUT_ROOT):
            parser.error(f"--output must be below {OUTPUT_ROOT}")
        folder.mkdir(parents=True, exist_ok=False)
    os.environ["ROS_LOG_DIR"] = str(folder / "ros_logs")
    print(folder, flush=True)
    package = ROOT/"src/mushr_autonomy/config"
    duration = args.duration or (9. if args.mode=="smoke" else 152.)
    for name, node in (("autonomy","autonomy"),("bridge","mushr_mujoco_bridge"),("localization","localization")):
        data = yaml.safe_load((package/f"{name}.yaml").read_text())
        data[node]["ros__parameters"]["full_circuit"] = True
        if name == "bridge":
            data[node]["ros__parameters"].update(duration_s=duration, seed=args.seed, obstacles=args.obstacles,
                real_time_factor=args.factor, command_log_dir=".", publish_truth=True, record_physics=True,
                wait_for_evaluator=True)
        if name == "autonomy":
            data[node]["ros__parameters"]["trace_path"] = "autonomy.jsonl"
        if name == "localization":
            data["/**"]["ros__parameters"]["trace_dir"] = "."
        (folder/f"{name}.yaml").write_text(yaml.safe_dump(data))
    command = ["ros2","launch","mushr_autonomy","autonomy.launch.py","enabled:=true",
               "config:=autonomy.yaml", "localization_config:=localization.yaml",
               "bridge_config:=bridge.yaml"]
    (folder/"environment.json").write_text(json.dumps(dict(command=command, command_cwd=".", mode=args.mode,
        platform=platform.platform(), python=platform.python_version(), mujoco=mujoco.__version__,
        arguments=vars(args) | {"output": "." if args.output else None}),indent=2))
    rclpy.init(args=[])
    node = rclpy.create_node("full_circuit_evaluation")
    truth, clocks, graph = {}, {}, set()
    observed = Counter()
    estimates = {"/wheel/odometry":{}, "/odometry/filtered":{}}
    qos = QoSProfile(depth=30,reliability=ReliabilityPolicy.BEST_EFFORT)
    latest_clock = -1
    readiness = {"epochs": [], "clock_reversals": []}
    stop_clock = round(duration*NANO)
    diagnostics = {}

    def clock(msg):
        nonlocal latest_clock
        ns = nanoseconds(msg.clock)
        receipt = monotonic_ns()
        if ns < latest_clock:
            readiness["clock_reversals"].append([latest_clock, ns, receipt])
            return
        latest_clock = ns
        clocks.setdefault(ns, receipt)
        readiness.setdefault("first_clock", [ns, receipt])
        readiness["last_clock"] = [ns, receipt]

    node.create_subscription(Clock, "/clock", clock, QoSProfile(depth=50))
    node.create_subscription(UInt64, "/mushr/sensor_epoch",
                             lambda msg: readiness["epochs"].append([msg.data, monotonic_ns()]), LATCHED)
    release = node.create_client(Trigger, "/mushr_mujoco_bridge/start")
    def observe_truth(msg):
        pos = msg.pose.position
        truth[nanoseconds(msg.header.stamp)] = (np.array([pos.x,pos.y,yaw(msg.pose.orientation)]),pos.z)

    node.create_subscription(PoseStamped,"/mushr/evaluation/physical_pose",observe_truth,qos)
    tf_buffer = Buffer()
    tf_listener = TransformListener(tf_buffer,node)
    records = folder/"ros_cdr"
    records.mkdir()
    manifest = {}
    files = []
    for i,(topic,message_type) in enumerate(STREAMS.items()):
        name = f"{i:02d}.cdr"
        manifest[name] = dict(topic=topic, type=f"{message_type.__module__.split('.')[0]}/msg/{message_type.__name__}")
        stream = (records/name).open("wb",buffering=262144)
        files.append(stream)

        def record(data, topic=topic, stream=stream):
            nonlocal stop_clock
            observed[topic] += 1
            stream.write(struct.pack("<QI",monotonic_ns(),len(data)))
            stream.write(data)
            if topic.endswith("/diagnostics") and topic != "/mushr/bridge/diagnostics":
                msg = deserialize_message(data,DiagnosticArray)
                if msg.status:
                    diagnostics[topic] = {field.key:field.value for field in msg.status[0].values}
            elif args.mode == "lap" and topic == "/mushr/autonomy/status":
                msg = deserialize_message(data,DiagnosticArray)
                if msg.status and msg.status[0].message in ("finished","safe_stop","solver_failure"):
                    stop_clock = min(stop_clock,nanoseconds(msg.header.stamp)+2*NANO)

        durable = topic.endswith(("/plan","/goal")) or topic == "/tf_static"
        node.create_subscription(message_type,topic,record,LATCHED if durable else qos,raw=True)
        if topic in estimates:
            def read_odometry(msg, topic=topic):
                estimates[topic][nanoseconds(msg.header.stamp)] = (xy_yaw(msg),msg.pose.covariance)
            node.create_subscription(Odometry,topic,read_odometry,qos)
    (records/"manifest.json").write_text(json.dumps(manifest,indent=2))
    tf_results = []
    try:
        with (folder/"launch.log").open("w") as log, (folder/"host.jsonl").open("w",buffering=1) as host:
            child = subprocess.Popen(command,cwd=folder,stdout=log,stderr=subprocess.STDOUT)
            started = monotonic()
            sample = started
            try:
                required_recordings = set(STREAMS) | {"/clock", "/mushr/sensor_epoch", "/mushr/wheel_radius"}
                missing = required_recordings if args.require_recorder else set()

                def recorder_subscribed(topic):
                    return any(endpoint.node_name == "rosbag2_recorder"
                               for endpoint in node.get_subscriptions_info_by_topic(topic))

                while monotonic() - started < 180.:
                    if child.poll() is not None:
                        raise RuntimeError(f"ROS launch exited during readiness, see {folder/'launch.log'}")
                    rclpy.spin_once(node, timeout_sec=.1)
                    if (latest_clock != 0 or not readiness["epochs"] or readiness["epochs"][-1][0] != 0
                            or not release.service_is_ready()):
                        continue
                    # Jazzy rosbag2 waits for a nonzero sim clock before discovering
                    # data topics. Verify its clock reader first, then its data readers
                    # once physics starts. The evaluation witness is already recording.
                    if args.require_recorder:
                        if not recorder_subscribed("/clock"):
                            continue
                        readiness["recorder_clock_reader_monotonic_ns"] = monotonic_ns()
                    drive = node.get_publishers_info_by_topic("/drive")
                    if [endpoint.node_name for endpoint in drive] != ["autonomy"]:
                        continue
                    future = release.call_async(Trigger.Request())
                    rclpy.spin_until_future_complete(node, future, timeout_sec=10.)
                    if not future.done() or not future.result().success:
                        raise RuntimeError("Bridge did not acknowledge the evaluation start")
                    readiness["release_monotonic_ns"] = monotonic_ns()
                    break
                else:
                    raise RuntimeError(f"Evaluation readiness timed out (clock={latest_clock}, epochs={readiness['epochs']})")
                started = monotonic()
                sample = started
                while latest_clock < stop_clock and monotonic()-started<180+duration*7:
                    if child.poll() is not None:
                        raise RuntimeError(f"ROS launch exited early, see {folder/'launch.log'}")
                    rclpy.spin_once(node,timeout_sec=.1)
                    if monotonic() >= sample:
                        sample = monotonic()+2.
                        ns = latest_clock
                        if missing:
                            missing = {topic for topic in required_recordings if not recorder_subscribed(topic)}
                            if not missing:
                                readiness["recorder_topics_ready"] = [ns, monotonic_ns()]
                        publishers = node.get_publishers_info_by_topic("/drive")
                        readers = node.get_subscriptions_info_by_topic("/mushr/evaluation/physical_pose")
                        if ns >= NANO:
                            graph.add((tuple(sorted(info.node_name for info in publishers)),
                                       tuple(sorted(info.node_name for info in readers))))
                            source = ns - 500_000_000
                            tf_results.append((source,all(tf_buffer.can_transform("map", frame, Time(nanoseconds=source))
                                                            for frame in ("base_link","lidar_link","camera_optical_frame"))))
                        host.write(json.dumps(dict(clock_ns=ns,wall_s=monotonic()-started,processes=processes(child.pid),
                            io=Path("/proc/pressure/io").read_text(), cpu=Path("/proc/pressure/cpu").read_text()))+"\n")
                assert latest_clock >= stop_clock, "Finite simulation did not reach its stop time"
                assert not readiness["clock_reversals"], "Simulation clock moved backwards"
                if missing:
                    raise RuntimeError(f"Recorder did not discover: {sorted(missing)}")
                settle = monotonic()+2.
                while monotonic()<settle:
                    rclpy.spin_once(node,timeout_sec=.05)
            finally:
                child.send_signal(signal.SIGINT)
                child.wait(timeout=45)
    finally:
        (folder/"readiness.json").write_text(json.dumps(readiness, indent=2))
        for fd in files:
            fd.close()
        node.destroy_node()
        rclpy.try_shutdown()
    np.savez_compressed(folder/"evaluation.npz",clock=np.asarray(sorted(clocks.items())),
                        truth=np.array([[ns,*pose,z] for ns,(pose,z) in sorted(truth.items())]),
                        tf=np.array(tf_results))
    (folder/"graph.json").write_text(json.dumps(sorted(graph),indent=2))
    report(folder,args.mode,truth,estimates,clocks,graph,observed,tf_results,diagnostics)


if __name__ == "__main__":
    main()
