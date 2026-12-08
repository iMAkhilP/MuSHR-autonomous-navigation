"""Convert a Milestone F witness recording into the standalone replay schema."""
import argparse
import json
import os
from pathlib import Path
import shutil
from struct import Struct

import mujoco
import numpy as np
from PIL import Image
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation

from evaluation_common import REPLAY_VIDEO, mission_results_path
from mushr_localization.localization import scan_from_message
from mushr_localization.transport import nanoseconds, xy_yaw
from mushr_projects.circuits import load_circuit
from mushr_projects.visualization.replay import load_replay, render_replay, restore

NANO = 1_000_000_000
RECORD = Struct('<QI')


def jsonl(path):
    with path.open() as file:
        return [json.loads(line) for line in file]


def write(path, value):
    path.write_text(json.dumps(value, allow_nan=False))


class Recording:
    def __init__(self, path):
        self.path = path
        self.streams = {meta['topic']: (path/'ros_cdr'/name, meta['type']) for name, meta
                        in json.loads((path/'ros_cdr/manifest.json').read_text()).items()}
        self.run, = path.glob('run_*')
        self.physics, = (p for p in self.run.glob('physics_*') if p.is_dir())
        self.metadata = json.loads((self.physics/'metadata.json').read_text())
        self.metrics = json.loads(mission_results_path(path).read_text())
        self.epoch = self.metadata['epoch_ns']

    def messages(self, topic):
        path, type_name = self.streams[topic]
        message_type = get_message(type_name)
        with path.open('rb') as file:
            while prefix := file.read(RECORD.size):
                _, length = RECORD.unpack(prefix)
                data = file.read(length)
                if len(data) != length:
                    raise ValueError(f'Truncated CDR record in {path}')
                yield deserialize_message(data, message_type)

    def stamp(self, message):
        return (nanoseconds(message.header.stamp) - self.epoch) / NANO

    def stamped(self, topic, frame):
        observations = {}
        for message in self.messages(topic):
            if message.header.frame_id != frame:
                raise ValueError(f'Unexpected frame on {topic}: {message.header.frame_id}')
            observations[self.stamp(message)] = message
        return dict(sorted(observations.items()))

    def telemetry(self, reference):
        spawn = reference.xy[0]
        heading = reference.yaw[0]
        c, s = np.cos(heading), np.sin(heading)
        return {key: (np.array(list(messages)), np.array(values)) for key, messages, values in (
            self.odometry('odometry','/wheel/odometry','odom', spawn, heading, np.array([[c,-s],[s,c]])),
            self.odometry('ekf','/odometry/filtered','map', np.zeros(2), 0., np.eye(2)))}

    def odometry(self, key, topic, frame, offset, heading, rotation):
        messages = self.stamped(topic, frame)
        values = []
        for message in messages.values():
            x, y, yaw = xy_yaw(message)
            values.append([*(rotation @ [x,y]+offset), yaw+heading, message.twist.twist.linear.x])
        return key, messages, values


def path_xy(message):
    return [[pose.pose.position.x, pose.pose.position.y] for pose in message.poses]


def camera(recording, output):
    folder = output/'sensors'
    folder.mkdir()
    optical = 'camera_optical_frame'
    detections = recording.stamped('/perception/camera/detections', optical)
    frames = []
    for i, (stamp, msg) in enumerate(recording.stamped('/camera/image_raw', optical).items()):
        if msg.encoding != 'rgb8' or msg.step < msg.width*3:
            raise ValueError(f'Unexpected RGB image layout at {stamp}')
        pixels = np.asarray(msg.data, dtype=np.uint8).reshape(msg.height,msg.step)[:, :msg.width*3]
        name = f'sensors/camera_{i:06d}.png'
        Image.fromarray(pixels.reshape(msg.height,msg.width,3)).save(output/name)
        frames.append(dict(time=stamp,file=name,detections=len(detections[stamp].detections) if stamp in detections else None))
    return frames


def scans(recording, plant, states):
    static = [tf.transform for msg in recording.messages('/tf_static') for tf in msg.transforms
              if tf.child_frame_id == 'lidar_link' and tf.header.frame_id == 'base_link']
    if len(static) != 1:
        raise ValueError('Exactly one recorded base_link to lidar_link static transform is required')
    indices = {round(t*NANO):i for i,t in enumerate(states['time'])}
    for stamp, msg in recording.stamped('/scan','lidar_link').items():
        scan = scan_from_message(msg,stamp,static[0])
        # For display, register actual scan rays against the physical pose at acquisition.
        restore(plant,states,indices[round(stamp*NANO)])
        state = plant.state()
        rotation = Rotation.from_quat(state.quat, scalar_first=True)
        points = rotation.apply(scan.rear_points()[scan.valid]) + state.rear
        yield dict(time=stamp,points=points.tolist(),valid_count=int(scan.valid.sum()))


def overlay(recording, reference):
    paths = {key: recording.stamped('/mushr/autonomy/'+topic,'map') for key,topic in (
        ('route','plan'),('prediction','prediction'),('horizon','reference_horizon'))}
    goal, = recording.stamped('/mushr/autonomy/goal','map').values()
    endpoint = [goal.pose.position.x,goal.pose.position.y]
    if not np.allclose(reference.xy[-1],endpoint):
        raise ValueError('Recorded goal differs from the course endpoint')
    active = []
    route_times = iter(paths['route'])
    next_route = next(route_times, None)
    bypass = False
    rows, events = [], []
    for entry in jsonl(recording.path/'autonomy.jsonl'):
        if 'event_ns' in entry:
            name = entry['event']
            events.append({**entry,'time':(entry['event_ns']-recording.epoch)/NANO})
            bypass = name in ('obstructed_bypass','recovery_connector') or (bypass and name != 'rejoined')
            continue
        stamp = (entry['decision_ns']-recording.epoch)/NANO
        while next_route is not None and next_route <= stamp:
            active = path_xy(paths['route'][next_route])
            next_route = next(route_times,None)
        row = dict(time=stamp,status=entry['status'],reason=entry.get('reason',''),bypass=bypass,
                   route=active,goal=endpoint,completed=entry['status']=='finished')
        for key in ('horizon','prediction'):
            if stamp in paths[key]:
                row[key] = path_xy(paths[key][stamp])
        rows.append(row)
    return rows, events


def prepare(source, output):
    recording = Recording(source)
    reference = load_circuit().course().ref
    plant, states = load_replay(recording.physics)
    output.mkdir(parents=True,exist_ok=False)
    shutil.copyfile(recording.physics/'trajectory.npz',output/'trajectory.npz')
    write(output/'metadata.json', {**recording.metadata,'application':'navigate','success':recording.metrics['success'],
                                   'source_recording':os.path.relpath(source.resolve(), output.resolve()),'scan_registration':'physical pose at acquisition'})
    np.savez_compressed(output/'routes.npz',**{'0':reference.xy})
    channels = {name: array for key,(times,poses) in recording.telemetry(reference).items()
                for name,array in ((key,poses),(key+'_time',times))}
    np.savez_compressed(output/'telemetry.npz',**channels)
    frames = camera(recording,output)
    scan_rows = list(scans(recording,plant,states))
    rows, events = overlay(recording,reference)
    write(output/'camera.json',frames)
    write(output/'scans.json',scan_rows)
    write(output/'overlays.json',rows)
    write(output/'metrics.json',{**recording.metrics,'events':events})
    write(output/'inventory.json',dict(physics_states=len(states['time']), rgb=len(frames), lidar=len(scan_rows),
              decisions=len(rows), predictors=sum('prediction' in row for row in rows),
              horizons=sum('horizon' in row for row in rows), ros_topics=recording.metrics['stream_counts']))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    actions = parser.add_subparsers(dest='action',required=True)
    convert = actions.add_parser('prepare')
    convert.add_argument('source',type=Path)
    convert.add_argument('output',type=Path,nargs='?',help='Defaults to replay/ beside the simulation recording')
    video = actions.add_parser('render')
    video.add_argument('recording',type=Path)
    video.add_argument('output',type=Path,nargs='?',help=f'Defaults to {REPLAY_VIDEO} beside the replay directory')
    video.add_argument('--interpolate',action='store_true')
    video.add_argument('--software',action='store_true',help='Render without offscreen multisampling')
    args = parser.parse_args()

    def reject_step(*_args, **_kwargs):
        raise AssertionError('Offline tools must never step MuJoCo physics')

    mujoco.mj_step = reject_step
    if args.action=='prepare':
        prepare(args.source,args.output or args.source.resolve().parent/'replay')
    else:
        output = args.output or args.recording.resolve().parent / REPLAY_VIDEO
        if output.exists() or (
            output.suffix.lower() in (".mp4", ".gif") and output.with_suffix(".timeline.json").exists()
        ):
            parser.error("Choose a new render output path")
        render_replay(args.recording,output,fps=60,width=1280,height=720,interpolate=args.interpolate,
                      multisample=not args.software)


if __name__ == '__main__':
    main()
