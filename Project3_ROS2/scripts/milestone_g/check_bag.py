"""Audit a recorded MCAP offline or verify the namespaced playback on localhost."""
import argparse
from collections import Counter
import json
import os
from pathlib import Path
import subprocess
from time import monotonic

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from rosgraph_msgs.msg import Clock
from rosidl_runtime_py.utilities import get_message
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer
import yaml

REQUIRED = {
    '/clock','/joint_states','/imu/data','/imu/velocity','/scan','/points','/camera/image_raw',
    '/camera/camera_info','/tf','/tf_static','/wheel/odometry','/odometry/filtered','/map',
    '/perception/lidar/occupied_cells','/perception/camera/detections','/drive',
    '/mushr/wheel_radius','/mushr/sensor_epoch','/mushr/autonomy/plan','/mushr/autonomy/goal',
    '/mushr/autonomy/reference_horizon','/mushr/autonomy/prediction','/mushr/autonomy/status',
    '/mushr/bridge/diagnostics','/mushr/localization/diagnostics','/mushr/wheel_odometry/diagnostics',
    '/mushr/rgb_perception/diagnostics',
}
STATIC_FRAMES = {'imu_link','lidar_link','camera_optical_frame'}
PREFIX = '/mushr/inspection'


def ns(stamp):
    return stamp.sec*1_000_000_000+stamp.nanosec


def inspect(bag, verify=False):
    meta = yaml.safe_load((bag/'metadata.yaml').read_text())['rosbag2_bagfile_information']
    if meta['storage_identifier']!='mcap':
        raise ValueError('Expected MCAP bag')
    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(bag),storage_id='mcap'),ConverterOptions('',''))
    types = {x.name:x.type for x in reader.get_all_topics_and_types()}
    counts = Counter()
    clocks, scans, record_times = [], [], []
    static_frames = set()
    sizes = meta['topics_with_message_count']
    expected = {r['topic_metadata']['name']:r['message_count'] for r in sizes}
    for topic in expected:
        counts[topic] = 0
    while reader.has_next():
        topic,data,record_time = reader.read_next()
        record_times.append(record_time)
        counts[topic] += 1
        if topic=='/clock':
            clocks.append(ns(deserialize_message(data,Clock).clock))
        elif topic=='/scan':
            msg = deserialize_message(data,LaserScan)
            if msg.header.frame_id != 'lidar_link':
                raise ValueError('Unexpected recorded LiDAR frame')
            scans.append(ns(msg.header.stamp))
        elif topic=='/tf_static':
            msg = deserialize_message(data,TFMessage)
            static_frames.update(tf.child_frame_id for tf in msg.transforms if tf.header.frame_id=='base_link')
        elif verify and counts[topic]==1:
            deserialize_message(data,get_message(types[topic]))
    if dict(counts)!=expected or sum(counts.values())!=meta['message_count']:
        raise ValueError('Bag metadata and decoded stream counts disagree')
    unexpected_empty = sorted(REQUIRED-counts.keys() | {t for t in REQUIRED if not counts[t]})
    # The gated bridge repeats time zero while the recorder discovers topics.
    # Treat a held initial clock as a pause, without accepting later repeats.
    initial_zero_count = 0
    for stamp in clocks:
        if stamp != 0:
            break
        initial_zero_count += 1
    running_clocks = clocks[max(0, initial_zero_count - 1):]
    clock_discontinuities = sum(a>=b for a,b in zip(running_clocks,running_clocks[1:]))
    scan_discontinuities = sum(a>=b for a,b in zip(scans,scans[1:]))
    if verify:
        assert not unexpected_empty, unexpected_empty
        assert static_frames==STATIC_FRAMES
        assert clock_discontinuities==0, 'Recovered /clock payloads are out of order'
        assert scan_discontinuities==0, 'Recovered LiDAR stamps are out of order'
        assert abs(min(scans)-min(clocks))<=200_000_000 and max(scans)<=max(clocks)
        assert max(record_times)<=max(clocks)+100_000_000, 'Storage uses a different time base'
    return dict(storage=meta['storage_identifier'], topic_types=types, topic_counts=counts,
                messages=sum(counts.values()), missing_or_empty=unexpected_empty,
                storage_duration_s=meta['duration']['nanoseconds']/1e9,
                clock_out_of_order=clock_discontinuities, scan_out_of_order=scan_discontinuities,
                startup_clock_repeats=max(0, initial_zero_count-1),
                storage_first_last_s=[min(record_times)/1e9,max(record_times)/1e9] if record_times else None,
                clock_first_last_s=[clocks[0]/1e9,clocks[-1]/1e9] if clocks else None,
                scan_first_last_s=[scans[0]/1e9,scans[-1]/1e9] if scans else None,
                static_frames=sorted(static_frames))


def playback(bag):
    os.environ['ROS_DOMAIN_ID'] = os.environ.get('MUSHR_INSPECTION_DOMAIN','89')
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    os.environ['FASTDDS_BUILTIN_TRANSPORTS'] = 'UDPv4'
    rclpy.init(args=[])
    node = rclpy.create_node('mushr_offline_playback_check')
    scan_stamps, clock_stamps, baseline_violations = [], [], set()
    frames = set()
    transforms = Buffer()
    qos = QoSProfile(depth=30,reliability=ReliabilityPolicy.BEST_EFFORT)
    durable = QoSProfile(depth=10,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(LaserScan,PREFIX+'/scan',lambda msg: scan_stamps.append(ns(msg.header.stamp)),qos)
    node.create_subscription(Clock,PREFIX+'/clock',lambda msg: clock_stamps.append(ns(msg.clock)),qos)

    def dynamic(message):
        for transform in message.transforms:
            transforms.set_transform(transform,'bag')

    node.create_subscription(TFMessage,PREFIX+'/tf',dynamic,qos)
    path = Path(__file__).with_name('bag.sh')
    child = subprocess.Popen([str(path.resolve()),'play',str(bag)])
    late = None
    try:
        until = monotonic()+150
        while child.poll() is None and monotonic()<until:
            rclpy.spin_once(node,timeout_sec=.15)
            names = {name for name,types in node.get_topic_names_and_types()}
            baseline_violations.update(names & {'/drive','/clock','/tf','/tf_static'})
            baseline_violations.update(name for name in names if name.startswith(PREFIX) and name.endswith('/drive'))
            if len(scan_stamps)>5 and late is None:
                def static(msg):
                    frames.update(tf.child_frame_id for tf in msg.transforms if tf.header.frame_id=='base_link')
                    for transform in msg.transforms:
                        transforms.set_transform_static(transform,'bag')
                late = node.create_subscription(TFMessage,PREFIX+'/tf_static',static,durable)
        assert child.poll()==0, 'Playback failed or timed out'
        assert len(scan_stamps)>5 and len(clock_stamps)>5
        assert frames==STATIC_FRAMES, frames
        assert all(transforms.can_transform('map',frame,Time()) for frame in STATIC_FRAMES)
        assert not baseline_violations, baseline_violations
        print(json.dumps(dict(domain=os.environ['ROS_DOMAIN_ID'], scans=len(scan_stamps), clock=len(clock_stamps),
                              late_tf_static_frames=sorted(frames), map_to_sensor_tf=True,
                              global_actuator_clock_or_tf=False),indent=2))
    finally:
        if child.poll() is None:
            child.terminate()
            child.wait(timeout=15)
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action',choices=['info','verify','verify-playback'])
    parser.add_argument('bag',type=Path)
    args = parser.parse_args()
    if args.action=='verify-playback':
        playback(args.bag)
    else:
        print(json.dumps(inspect(args.bag,args.action=='verify'),indent=2))


if __name__ == '__main__':
    main()
