"""Simulated instrument drivers. Only this layer queries simulator sensor geometry."""
from dataclasses import dataclass, asdict
from time import perf_counter
import cv2
import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation
from .observations import Scan

@dataclass
class Settings:
    rays: int = 180
    horizontal_fov: float = 360.
    cloud_rays: int = 72
    elevations: tuple = (-12., -3., 4., 12.)
    mount: tuple = (-.035325, 0., .255)
    mount_rpy: tuple = (0., 0., 0.)
    minimum: float = .06
    maximum: float = 10.
    noise: float = 1.
    dropout: float = .005
    pixel_std: float = .8
    width: int = 160
    height: int = 120
    native_hz: int = 10
    scan_hz: int = 5
    camera_hz: int = 5
    cloud_hz: int = 1

@dataclass
class Reading:
    time: float
    name: str
    frame: str
    units: str
    values: np.ndarray
    std: float

def detect(rgb):
    hsv = cv2.cvtColor(rgb,cv2.COLOR_RGB2HSV)
    mask = (((hsv[:,:,0]<12)|(hsv[:,:,0]>170)) & (hsv[:,:,1]>105) & (hsv[:,:,2]>45)).astype("uint8")
    n,labels,stats,_ = cv2.connectedComponentsWithStats(mask)
    boxes = []
    clean = np.zeros_like(mask)
    for i in range(1,n):
        x,y,w,h,pixels = stats[i]
        if pixels>=6:
            boxes.append([int(v) for v in (x,y,w,h)])
            clean[labels==i]=1
    overlay = rgb.copy()
    for x,y,w,h in boxes:
        cv2.rectangle(overlay,(x,y),(x+w-1,y+h-1),(0,255,80),1)
    return boxes,overlay,clean

class Instruments:
    def __init__(self,plant,seed,settings):
        self.p,self.c,self.rng = plant,settings,np.random.default_rng(seed)
        self.renderer = None
        self.basis = Rotation.from_euler("xyz",settings.mount_rpy).as_matrix()
        self.origin = np.array(settings.mount)+[.158,0,0]
        self.cid = plant.model.camera("buddy_realsense_d435i").id
        self.option = mj.MjvOption()
        # The optical center is inside the decorative camera housing.
        self.option.geomgroup[2]=0

    def native(self):
        p,c = self.p,self.c
        rows={}
        for key,unit,sigma in [("accelerometer","m/s^2",.04),("gyro","rad/s",.003),("velocimeter","m/s",.012),
                               ("steering","rad",.001),("wheels","rad/s",.04)]:
            if key=="steering":
                raw=p.data.joint("buddy_steering_wheel").qpos
            elif key=="wheels":
                raw=p.data.qvel[p._wheel_dofs]
            else:
                raw=p.data.sensor("buddy_"+key).data
            std=c.noise*sigma
            rows[key]=Reading(p.data.time,key,"buddy_imu" if key not in ("wheels","steering") else "joint",
                              unit,raw+self.rng.normal(0,std,len(raw)),std)
        return rows

    def scan(self,cloud=False):
        c,p=self.c,self.p
        n=c.cloud_rays if cloud else c.rays
        az=np.linspace(-c.horizontal_fov/2,c.horizontal_fov/2,n,endpoint=False)
        a,e=np.meshgrid(np.deg2rad(az),np.deg2rad(c.elevations if cloud else [0.]))
        directions=np.stack([np.cos(a)*np.cos(e),np.sin(a)*np.cos(e),np.sin(e)],axis=-1).reshape(-1,3)
        body=p.data.xmat[p.bid].reshape(3,3)
        origin=p.data.xpos[p.bid]+body@c.mount
        world=np.ascontiguousarray(directions@(body@self.basis).T)
        ids=np.empty(len(world),np.int32)
        dist=np.empty(len(world))
        mj.mj_multiRay(p.model,p.data,origin,world.ravel(),np.array([1,1,0,0,0,0],np.uint8),
                       True,-1,ids,dist,None,len(world),c.maximum)
        lost=self.rng.random(len(dist))<c.dropout
        free=(~lost)&((dist<0)|(dist>c.maximum))
        valid=(~lost)&(dist>=c.minimum)&(dist<=c.maximum)
        ranges=np.where(valid,np.clip(dist+self.rng.normal(0,.009*c.noise,len(dist)),c.minimum,c.maximum),np.nan)
        return Scan(p.data.time,directions,ranges,valid,free,self.origin,self.basis,c.maximum)

    def camera(self):
        c,p=self.c,self.p
        if self.renderer is None:
            self.renderer=mj.Renderer(p.model,width=c.width,height=c.height)
        r=self.renderer
        r.update_scene(p.data,camera=self.cid,scene_option=self.option)
        rgb=r.render().copy()
        rgb=np.clip(rgb+self.rng.normal(0,c.pixel_std*c.noise,rgb.shape),0,255).astype(np.uint8)
        tic=perf_counter()
        boxes,overlay,mask=detect(rgb)
        processing=perf_counter()-tic
        r.enable_depth_rendering()
        depth=r.render().copy()
        r.disable_depth_rendering()
        # Segmentation is an evaluation label only. The detector has already returned.
        r.enable_segmentation_rendering()
        seg=r.render().copy()
        r.disable_segmentation_rendering()
        red_ids=[p.model.geom(b.name).id for b in p.boxes if b.rgba[0]>2*b.rgba[1]]
        expected=(seg[:,:,1]==int(mj.mjtObj.mjOBJ_GEOM)) & np.isin(seg[:,:,0],red_ids)
        fp=int(np.count_nonzero(mask & ~expected))
        fn=int(np.count_nonzero(expected & ~mask.astype(bool)))
        return rgb,overlay,depth,boxes,fp,fn,int(expected.sum()),processing

    def calibration(self):
        m,c=self.p.model,self.c
        f=c.height/(2*np.tan(np.deg2rad(m.cam_fovy[self.cid])/2))
        return dict(config=asdict(c),lidar_rear_xyz=self.origin.tolist(),lidar_axes=self.basis.tolist(),
                    camera="buddy_realsense_d435i",K=[[f,0,(c.width-1)/2],[0,f,(c.height-1)/2],[0,0,1]],
                    camera_body_xyz=m.cam_pos[self.cid].tolist(),camera_body_quat_wxyz=m.cam_quat[self.cid].tolist(),
                    imu_body_xyz=m.site("buddy_imu").pos.tolist(),imu_body_quat_wxyz=m.site("buddy_imu").quat.tolist(),
                    lidar_frame="mount +X forward +Y left +Z up; ranges metres",camera_axes="MuJoCo +X right +Y up -Z forward",
                    depth="optical-axis metres; 16-bit PNG millimetres; clipped at 65.535 m",
                    native_units={"accelerometer":"specific force m/s^2","gyro":"rad/s","velocimeter":"m/s","steering":"rad","wheels":"rad/s"})

    def close(self):
        if self.renderer is not None:
            self.renderer.close()

