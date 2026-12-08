"""Decode the complete MP4 and check display, physics, and observation timestamps."""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('recording',type=Path)
    parser.add_argument('video',type=Path)
    args = parser.parse_args()
    sidecar = json.loads(args.video.with_suffix('.timeline.json').read_text())
    frames = np.asarray(sidecar['frame_time_s'])
    displayed = np.asarray(sidecar['state_time_s'])
    with np.load(args.recording/'trajectory.npz') as trajectory:
        times = trajectory['time']
    assert np.allclose(np.diff(frames),1./60)
    assert len(frames)==int(np.floor((times[-1]-times[0])*60+1e-8))+1
    assert np.max(abs(displayed-frames))<=.005+1e-9
    assert len(sidecar['sensor_frames'])==len(frames)
    camera = json.loads((args.recording/'camera.json').read_text())
    scans = json.loads((args.recording/'scans.json').read_text())
    camera_index = np.searchsorted([r['time'] for r in camera],frames+1e-10,side='right')-1
    scan_index = np.searchsorted([r['time'] for r in scans],frames+1e-10,side='right')-1
    for i, row in enumerate(sidecar['sensor_frames']):
        if camera_index[i]>=0:
            sample = camera[camera_index[i]]
            assert row['camera_file']==sample['file'] and row['camera_time_s']==sample['time']
        else:
            assert row['camera_time_s'] is None
        if scan_index[i]>=0:
            sample = scans[scan_index[i]]
            assert row['lidar_time_s']==sample['time']
            assert row['lidar_valid']==row['lidar_rendered']==sample['valid_count']
        else:
            assert row['lidar_time_s'] is None
    reader = cv2.VideoCapture(str(args.video))
    count=0
    try:
        assert reader.isOpened()
        assert np.isclose(reader.get(cv2.CAP_PROP_FPS),60.)
        while True:
            ok, frame = reader.read()
            if not ok:
                break
            assert frame.shape==(720,1280,3)
            count += 1
    finally:
        reader.release()
    assert count==len(frames)
    print(json.dumps(dict(width=1280,height=720,fps=60,decoded_frames=count,mp4_duration_s=count/60,
                          recording_span_s=float(times[-1]-times[0]),mode=sidecar['mode'],
                          max_state_time_offset_ms=float(np.max(abs(displayed-frames))*1e3),
                          rgb_acquisitions_used=len(set(camera_index[camera_index>=0])),
                          lidar_acquisitions_used=len(set(scan_index[scan_index>=0])),
                          every_valid_scan_point_rendered=True),indent=2))


if __name__ == '__main__':
    main()
