"""Restore recorded simulator states and render the original meshes offline."""
import json
import warnings
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image

from mushr_projects.resources import verify_vendor, writable_output
from .overlays import decorations, draw_lidar
from .hud import TelemetryPanel
from mushr_projects.simulation import Box, Plant, UPSTREAM_SHA


def load_replay(run_dir):
    directory = Path(run_dir)
    meta = json.loads((directory / "metadata.json").read_text(encoding="utf-8"))
    sha = meta["upstream_sha"]
    if sha != UPSTREAM_SHA:
        raise ValueError("Replay model and dataset upstream revisions differ")
    verify_vendor()
    from mushr_projects.simulation.barriers import BarrierLoop
    plant = Plant([Box(**b) for b in meta.get("boxes", [])],
                  barriers=[BarrierLoop(**b) for b in meta.get("barriers", [])], settle=False)
    with np.load(directory / "trajectory.npz", allow_pickle=False) as z:
        fields = ("time", "qpos", "qvel", "ctrl", "act", "mocap_pos", "mocap_quat")
        states = {k: z[k] for k in fields if k in z.files}
    t = states["time"]
    if len(t) == 0 or not np.all(np.isfinite(t)) or not np.all(np.diff(t) > 0):
        raise ValueError("Replay timestamps must increase strictly")
    for name in fields[1:]:
        shape = getattr(plant.data, name).shape
        if name not in states and 0 in shape:
            continue
        if name not in states or states[name].shape != (len(t), *shape):
            raise ValueError(f"Replay field {name} does not match model")
    return plant, states


def restore(plant, states, i):
    for name, series in states.items():
        if name != "time":
            getattr(plant.data, name)[:] = series[i]
    plant.data.time = states["time"][i]
    mujoco.mj_forward(plant.model, plant.data)



def restore_between(plant, states, i, stamp):
    """Evaluate a display pose on the joint manifold, holding commands at the last sample."""
    times=states["time"]
    if i+1==len(times) or stamp<=times[i]+1e-9:
        restore(plant,states,i)
        return
    t0,t1=times[i:i+2]
    alpha=np.clip((stamp-t0)/(t1-t0),0.,1.)
    model,data=plant.model,plant.data
    tangent=np.empty(model.nv)
    mujoco.mj_differentiatePos(model,tangent,t1-t0,states["qpos"][i],states["qpos"][i+1])
    data.qpos[:]=states["qpos"][i]
    mujoco.mj_integratePos(model,data.qpos,tangent,alpha*(t1-t0))
    data.ctrl[:]=states["ctrl"][i]
    if "act" in states:
        data.act[:] = states["act"][i]
    for name in ("qvel","mocap_pos"):
        if name in states:
            left,right=states[name][i:i+2]
            getattr(data,name)[:]=left+alpha*(right-left)
    if "mocap_quat" in states:
        for j,(a,b) in enumerate(zip(*states["mocap_quat"][i:i+2])):
            dot=np.dot(a,b)
            if dot<0:
                b,dot=-b,-dot
            if dot>.9995:
                q=(1-alpha)*a+alpha*b
                data.mocap_quat[j]=q/np.linalg.norm(q)
            else:
                angle=np.arccos(np.clip(dot,-1,1))
                data.mocap_quat[j]=(np.sin((1-alpha)*angle)*a+np.sin(alpha*angle)*b)/np.sin(angle)
    data.time=t0+alpha*(t1-t0)
    mujoco.mj_forward(model,data)


def timeline(times, fps):
    """Use a uniform frame clock and prefer the earlier physics state on ties."""
    count = int(np.floor((times[-1]-times[0])*fps+1e-8))+1
    targets = times[0]+np.arange(count)/fps
    after = np.minimum(np.searchsorted(times, targets),len(times)-1)
    before = np.maximum(after-1,0)
    nearest = np.where(abs(times[before]-targets)<=abs(times[after]-targets)+1e-10,before,after)
    return targets, nearest


def latest(times, stamp):
    """Hold discrete observations on their own clock."""
    return int(np.searchsorted(times,stamp+1e-10,side="right"))-1


def scan_points(scan, height):
    if "points" in scan:
        points = np.asarray(scan["points"],dtype=float).reshape(-1,3)
    else:
        xy = np.asarray(scan.get("hits",[]),dtype=float).reshape(-1,2)
        points = np.column_stack((xy,np.full(len(xy),height)))
    if len(points)!=scan.get("valid_count",len(points)) or not np.isfinite(points).all():
        raise ValueError("Recorded LiDAR points do not match the valid-return count")
    return points


class Playback:
    def __init__(self, directory, overlays=True, view="follow", *, camera=True):
        from scipy.spatial.transform import Rotation

        directory = Path(directory).resolve()
        self.directory = directory
        self.plant, self.states = load_replay(directory)
        self.times = self.states["time"]
        self.meta = json.loads((directory/"metadata.json").read_text())
        rows_file = directory/"overlays.json"
        self.rows = json.loads(rows_file.read_text()) if rows_file.is_file() else []
        if self.rows and "time" in self.rows[0]:
            self.overlay_times = np.asarray([row["time"] for row in self.rows])
        elif self.rows and len(self.rows)!=len(self.times):
            raise ValueError("Legacy overlay count must match state timestamps")
        else:
            self.overlay_times = self.times if self.rows else []
        if len(self.overlay_times) and not np.all(np.diff(self.overlay_times)>0):
            raise ValueError("Overlay timestamps must increase strictly")
        self.routes = {}
        routes_file = directory/"routes.npz"
        if self.rows and routes_file.is_file():
            with np.load(routes_file,allow_pickle=False) as routes:
                self.routes = {key:routes[key] for key in routes.files}
        self.reference = self.routes.get("0",[])
        if self.meta.get("application")=="track" and not len(self.reference) and self.rows:
            self.reference = np.asarray(self.rows[0].get("route",[]))
        qpos = self.states["qpos"]
        self.trail = qpos[:,:2]+Rotation.from_quat(qpos[:,3:7],scalar_first=True).apply(self.plant._rear_offset)[:,:2]
        self.telemetry = {}
        telemetry_file = directory/"telemetry.npz"
        if self.rows and telemetry_file.is_file():
            with np.load(telemetry_file,allow_pickle=False) as data:
                self.telemetry = {key:data[key] for key in data.files}
        scans_file = directory/"scans.json"
        self.scans = json.loads(scans_file.read_text()) if scans_file.is_file() else []
        self.scan_times = [scan["time"] for scan in self.scans]
        height = self.meta.get("calibration",{}).get("lidar_rear_xyz",[0,0,.138])[2]
        self.scan_points = [scan_points(scan,height) for scan in self.scans]
        self.legacy_points = [] if self.scans else [scan_points(row,height) for row in self.rows]
        self.max_returns = max(map(len,self.scan_points or self.legacy_points),default=0)
        self.show = overlays and bool(self.rows)
        camera_file = directory/"camera.json"
        self.camera_frames = (json.loads(camera_file.read_text())
                              if camera and self.show and camera_file.is_file() else [])
        self.camera_times = [frame["time"] for frame in self.camera_frames]
        for times in (self.scan_times,self.camera_times):
            if not np.all(np.isfinite(times)) or not np.all(np.diff(times)>0):
                raise ValueError("Recorded sensor timestamps must be finite and increase strictly")
        self.camera_index = -1
        self.camera_image = None
        self.frame_sensors = []
        self.view = view
        metrics_file = directory/"metrics.json"
        self.events = json.loads(metrics_file.read_text()).get("events",[]) if self.show and metrics_file.is_file() else []
        self.event_times = [event["time"] for event in self.events]

    def camera(self, cam):
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        cam.azimuth, cam.elevation, cam.distance = 125., -54., 3.9
        if self.view == "overview":
            path = np.vstack((self.trail,self.reference)) if len(self.reference) else self.trail
            for loop in self.meta.get("barriers",[]):
                path = np.vstack((path,loop["outer"]))
            lo,hi = path.min(axis=0),path.max(axis=0)
            cam.lookat[:] = [*(.5*(lo+hi)),.05]
            cam.azimuth,cam.elevation = 90.,-70.
            cam.distance = max(3.9,np.linalg.norm(hi-lo)*1.27)

    def follow(self, cam):
        xy = self.plant.data.xpos[self.plant.bid]
        forward = self.plant.data.xmat[self.plant.bid].reshape(3,3)[:,0]
        cam.lookat[:] = xy+.48*forward+[0,0,.04]

    def observations(self, stamp):
        index = latest(self.overlay_times,stamp)
        row = dict(self.rows[index]) if index>=0 else {}
        tails = {}
        for key in ("odometry","ekf"):
            if key not in self.telemetry:
                continue
            times = self.telemetry[key+"_time"]
            end = latest(times,stamp)+1
            if end:
                start = 0 if self.view=="overview" else np.searchsorted(times,stamp-5.)
                tails[key] = self.telemetry[key][start:end,:2]
                row[key] = self.telemetry[key][end-1]
        if "ekf" not in row and "estimate" in row:
            row["ekf"] = row["estimate"]
            start = 0 if self.view=="overview" else max(0,latest(self.overlay_times,stamp-5.))
            tails["ekf"] = [r["estimate"][:2] for r in self.rows[start:index+1] if "estimate" in r]
        scan = latest(self.scan_times,stamp)
        if scan>=0:
            row["lidar_points"] = self.scan_points[scan]
            row["lidar_time"] = self.scan_times[scan]
        elif self.legacy_points and index>=0:
            row["lidar_points"] = self.legacy_points[index]

        camera = latest(self.camera_times,stamp)
        if camera>=0:
            descriptor = self.camera_frames[camera]
            if self.camera_index!=camera:
                path = (self.directory/descriptor["file"]).resolve()
                if not path.is_relative_to(self.directory):
                    raise ValueError("Camera image path leaves the recording directory")
                with Image.open(path) as image:
                    self.camera_image = image.convert("RGB")
                self.camera_index = camera
            row["camera_image"] = self.camera_image
            row["camera_time"] = descriptor["time"]
            row["camera_file"] = descriptor["file"]
        event = latest(self.event_times,stamp)
        if event>=0 and stamp-self.event_times[event]<1.3:
            row["event"] = self.events[event]["event"]
        if stamp>=self.times[-1]-1e-9 and self.meta.get("success"):
            row["completed"] = True
        return row,tails

    def paint(self, scene, row, tails):
        lidar = draw_lidar(scene,row.get("lidar_points",[]))
        row["lidar_rendered"] = lidar
        drawn = {"hits"} if lidar else set()
        if not self.show:
            return drawn
        paths = dict(tails)
        paths["reference"] = self.reference
        if "route_id" in row:
            route = self.routes.get(str(row["route_id"]),[])
            i = row["route_index"]
            paths["route"] = route[max(0,i-10):i+160] if self.view=="follow" else route
        elif self.meta.get("application")!="track":
            paths["route"] = row.get("route",[])
        if self.meta.get("application")=="track":
            paths.pop("route",None)
        for key in ("horizon","prediction"):
            paths[key] = row.get(key,[])
        return drawn | decorations(scene,row,paths,self.plant.data.xpos[self.plant.bid,:2],self.view)

    def frames(self, fps, width, height, *, final_only=False, interpolate=False):
        cam = mujoco.MjvCamera()
        self.camera(cam)
        targets, nearest = timeline(self.times,fps)
        if final_only:
            targets,nearest = self.times[-1:],[len(self.times)-1]
        panel_width = round(width*.27) if self.show else 0
        sparse = len(self.times)<2 or len(np.unique(nearest))<len(targets) or np.max(np.diff(self.times))>1/fps+1e-9
        panel = TelemetryPanel(panel_width,height,self.meta,sparse and not final_only) if self.show else None
        scene_width = width-panel_width
        framebuffer = self.plant.model.vis.global_
        framebuffer.offwidth = scene_width
        framebuffer.offheight = height
        capacity = max(4096,self.plant.model.ngeom+self.max_returns+2048)
        self.frame_sensors.clear()
        with mujoco.Renderer(self.plant.model,width=scene_width,height=height,max_geom=capacity) as renderer:
            for stamp, idx in zip(targets,nearest):
                if interpolate:
                    restore_between(self.plant,self.states,latest(self.times,stamp),stamp)
                else:
                    restore(self.plant,self.states,idx)
                if self.view=="follow":
                    self.follow(cam)
                renderer.update_scene(self.plant.data,camera=cam)
                renderer.scene.flags[mujoco.mjtRndFlag.mjRND_REFLECTION] = False
                row,tails = self.observations(stamp)
                drawn = self.paint(renderer.scene,row,tails)
                self.frame_sensors.append(dict(lidar_time_s=row.get("lidar_time"),
                                               lidar_valid=len(row.get("lidar_points",[])),
                                               lidar_rendered=row["lidar_rendered"],
                                               camera_time_s=row.get("camera_time"),
                                               camera_file=row.get("camera_file")))
                img = Image.fromarray(renderer.render())
                if panel is not None:
                    img = panel.compose(img,row,drawn,stamp,self.plant.data.time,interpolate)
                yield img

    def interactive(self):
        """Play the recorded states once. Drag/scroll using the native viewer camera."""
        from time import perf_counter, sleep
        import mujoco.viewer

        plant = self.plant
        displayed = 0
        with mujoco.viewer.launch_passive(plant.model,plant.data) as viewer:
            with viewer.lock():
                self.camera(viewer.cam)
            start = perf_counter()
            for i,stamp in enumerate(self.times):
                if not viewer.is_running():
                    break
                with viewer.lock():
                    restore(plant,self.states,i)
                    viewer.user_scn.ngeom = 0
                    row,tails = self.observations(stamp)
                    self.paint(viewer.user_scn,row,tails)
                    if self.view=="follow":
                        self.follow(viewer.cam)
                viewer.sync()
                displayed += 1
                if i+1<len(self.times):
                    sleep(max(0.,self.times[i+1]-self.times[0]-(perf_counter()-start)))
        return displayed


def write_movie(output, frames, fps):
    import cv2
    output = writable_output(output)
    writer = None
    try:
        for img in frames:
            if writer is None:
                writer = cv2.VideoWriter(str(output), cv2.VideoWriter_fourcc(*"mp4v"), fps, img.size)
                if not writer.isOpened():
                    raise RuntimeError("OpenCV MPEG-4 encoder unavailable")
            writer.write(cv2.cvtColor(np.asarray(img.convert("RGB")), cv2.COLOR_RGB2BGR))
    finally:
        if writer is not None:
            writer.release()
    reader = cv2.VideoCapture(str(output))
    try:
        if not reader.read()[0]:
            raise IOError("Could not decode exported video")
    finally:
        reader.release()


def render_replay(run_dir, out_file, fps=60, width=1280, height=720, *,
                  view="follow", overlays=True, interpolate=False, camera=True, multisample=True):
    if not 0 < fps <= 120:
        raise ValueError("FPS must lie in (0,120]")
    out = writable_output(out_file)
    out.parent.mkdir(parents=True, exist_ok=True)
    playback = Playback(run_dir,overlays,view,camera=camera)
    if not multisample:
        playback.plant.model.vis.quality.offsamples = 0
    frames = playback.frames(fps, width, height, final_only=out.suffix.lower()==".png",interpolate=interpolate)
    try:
        suffix = out.suffix.lower()
        if suffix in (".mp4",".gif"):
            targets, indices = timeline(playback.times,fps)
            selected = playback.times[indices]
            error = selected-targets
            gaps = np.diff(playback.times)
            max_gap = float(gaps.max()) if len(gaps) else None
            distinct = int(len(np.unique(indices)))
            adequate = len(gaps)>0 and max_gap<=1/fps+1e-9 and distinct==len(targets)
            if not adequate:
                warnings.warn(f"Recording cadence is too sparse for {fps} FPS physics-state replay. "
                              f"Nearest mode selects {distinct} distinct states for {len(targets)} frames.",
                              stacklevel=2)
            report = dict(mode="interpolated_display" if interpolate else "nearest_recorded",
                          offscreen_samples=int(playback.plant.model.vis.quality.offsamples),
                          fps=fps, frame_count=len(targets), physics_state_count=len(playback.times),
                          median_snapshot_interval_s=float(np.median(gaps)) if len(gaps) else None,
                          largest_snapshot_gap_s=max_gap, supports_distinct_snapshots=adequate,
                          nearest_distinct_states=distinct, nearest_max_abs_error_s=float(abs(error).max()),
                          nearest_rms_error_s=float(np.sqrt(np.mean(error**2))),
                          frame_time_s=targets.tolist(),
                          state_time_s=(targets if interpolate else selected).tolist())
        if suffix == ".mp4":
            write_movie(out, frames, fps)
            report["sensor_frames"] = playback.frame_sensors
            report["lidar_source"] = "timestamped_scan" if playback.scans else "legacy_overlay"
            out.with_suffix(".timeline.json").write_text(json.dumps(report,indent=2),encoding="utf-8")
        elif suffix == ".gif":
            images = [img.convert("P", palette=Image.Palette.ADAPTIVE, colors=160) for img in frames]
            images[0].save(out, save_all=True, append_images=images[1:],
                           duration=round(1000/fps), loop=0)
            out.with_suffix(".timeline.json").write_text(json.dumps(report,indent=2),encoding="utf-8")
        elif suffix == ".png":
            # Show the terminal physical state, including the complete traveled path.
            next(frames).save(out)
        elif not suffix:
            out.mkdir(parents=True, exist_ok=True)
            for i,img in enumerate(frames):
                img.save(out/f"frame_{i:05}.png")
        else:
            raise ValueError("Choose .png, .gif, .mp4 or a directory for PNG frames")
    finally:
        frames.close()
    return out
