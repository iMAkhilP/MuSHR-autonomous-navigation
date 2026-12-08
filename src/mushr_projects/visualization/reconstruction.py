"""Accumulate timestamped multibeam returns in the planar EKF map frame."""
import json
from pathlib import Path

import numpy as np

from mushr_projects.navigation.estimation import rot
from mushr_projects.navigation.observations import Scan
from mushr_projects.resources import writable_output


def map_returns(scan: Scan, estimate, minimum=0.):
    """Rear-axle pose is [x, y, yaw, ...]. Map z=0 is the rear-frame origin."""
    pose = np.asarray(estimate, dtype=float)
    if pose.ndim != 1 or len(pose) < 3 or not np.isfinite(pose[:3]).all():
        raise ValueError("Expected a finite rear-axle x, y, yaw estimate")
    keep = (scan.valid & np.isfinite(scan.ranges) & (scan.ranges > 0)
            & (scan.ranges >= minimum) & (scan.ranges <= scan.maximum)
            & np.isfinite(scan.directions).all(axis=1))
    points = scan.rear_points()[keep]
    points[:, :2] = points[:, :2] @ rot(pose[2]).T + pose[:2]
    return points[np.isfinite(points).all(axis=1)]


class Accumulator:
    """Map-frame hits with original acquisition times. One estimate per scan."""
    def __init__(self):
        self.frames = []
        self.timestamps = []

    def add(self, scan, pose_time, estimated_pose, minimum=0.):
        if not np.isfinite(scan.time) or not np.isclose(scan.time, pose_time, atol=1e-7, rtol=0):
            raise ValueError("A time-aligned estimated pose is required for each scan")
        if self.timestamps and scan.time <= self.timestamps[-1]:
            raise ValueError("Scan times must increase")
        xyz = map_returns(scan, estimated_pose, minimum)
        self.frames.append(np.column_stack((xyz, np.full(len(xyz), scan.time))))
        self.timestamps.append(scan.time)

    def points(self, voxel=0.):
        if not np.isfinite(voxel) or voxel < 0:
            raise ValueError("Voxel size must be finite and nonnegative")
        if not self.frames or not any(len(frame) for frame in self.frames):
            raise ValueError("No valid LiDAR returns")
        points = np.concatenate(self.frames)
        if voxel:
            cells = np.floor(points[:, :3] / voxel).astype(np.int64)
            _, first = np.unique(cells, axis=0, return_index=True)
            points = points[np.sort(first)]
        return points


def reconstruct(recording, output, voxel=0., preview=None):
    directory = Path(recording)
    output = writable_output(output)
    preview = writable_output(preview) if preview is not None else None
    if output.suffix.lower() != ".ply" or (preview and preview.suffix.lower() != ".png"):
        raise ValueError("Choose .ply for the cloud and .png for its preview")
    if output.exists() or (preview and preview.exists()):
        raise FileExistsError("Choose fresh cloud and preview destinations")
    cfg = json.loads((directory / "metadata.json").read_text())["calibration"]["config"]
    acc = Accumulator()
    for file in sorted((directory / "sensors").glob("*_cloud.npz")):
        with np.load(file, allow_pickle=False) as z:
            t = float(z["time"])
            scan = Scan(t, z["directions"], z["ranges"], z["valid"], ~z["valid"],
                        z["origin"], z["basis"], cfg["maximum"])
            # Legacy cloud files stored the estimate synchronously with the scan.
            pose_time = float(z["pose_time"]) if "pose_time" in z else t
            acc.add(scan, pose_time, z["estimated_pose"], cfg["minimum"])
    points = acc.points(voxel)
    header = ("ply\nformat ascii 1.0\ncomment map frame from rear-axle EKF; metres and seconds\n"
              f"element vertex {len(points)}\nproperty double x\nproperty double y\n"
              "property double z\nproperty double time\nend_header")
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("x", encoding="ascii") as stream:
        np.savetxt(stream, points, fmt="%.17g", header=header, comments="")
    if preview:
        draw_cloud(points, preview)
    return dict(scans=len(acc.frames), scan_times=acc.timestamps,
                valid_returns=sum(map(len, acc.frames)), vertices=len(points),
                voxel_m=voxel, ply=str(output))


def draw_cloud(points, output):
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.figure import Figure

    from matplotlib.ticker import MaxNLocator

    fig = Figure(figsize=(8, 6), layout="constrained")
    FigureCanvasAgg(fig)
    ax = fig.add_subplot(projection="3d")
    dots = ax.scatter(*points[:, :3].T, c=points[:, 3], cmap="viridis", s=3, depthshade=False)
    ax.set(xlabel="Map x (m)", ylabel="Map y (m)", zlabel="Height (m)",
           title="Accumulated 3D LiDAR returns in the estimated map frame")
    span = np.maximum(np.ptp(points[:, :3], axis=0), .1)
    ax.set_box_aspect(span * [1., 1., 4.])
    ax.set_zlabel("Height (m, 4x display scale)")
    ax.zaxis.set_major_locator(MaxNLocator(3))
    ax.view_init(elev=26, azim=-65)
    fig.colorbar(dots, ax=ax, location="bottom", shrink=.72, pad=.06, label="Scan time (s)")
    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=140)
