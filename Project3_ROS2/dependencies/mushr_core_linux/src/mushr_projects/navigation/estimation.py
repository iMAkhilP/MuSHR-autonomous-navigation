"""Ackermann EKF at the rear axle and pose observations from measured landmarks."""
import numpy as np
from scipy.spatial import cKDTree
from mushr_projects.control.reference import WHEELBASE,wrap

def rot(yaw):
    c,s=np.cos(yaw),np.sin(yaw)
    return np.array([[c,-s],[s,c]])

def measured_twist(sample, yaw, dt):
    """Rear-axle displacement from native body velocity and IMU yaw rate."""
    axes = rot(yaw+.5*dt*sample.yaw_rate)
    # The Nano IMU is 0.153 m ahead of the rear axle.
    body = np.array([sample.forward_speed,sample.lateral_speed-.153*sample.yaw_rate])
    return dt*axes@body, axes



class DeadReckoning:
    """Standalone circuit integrity odometry, conditional on its launch pose."""
    def __init__(self, initial):
        self.pose = np.array(initial, dtype=float)
        self.time = 0.
        self.covariance = np.zeros((3, 3))

    def observe(self, sample):
        self.advance(sample.time, sample)

    def advance(self, time, sample):
        dt = time - self.time
        delta, axes = measured_twist(sample, self.pose[2], dt)
        F = np.eye(3)
        F[:2, 2] = [-delta[1], delta[0]]
        G = np.eye(3) * dt
        G[:2, :2] = dt * axes
        G[:2, 2] = dt * (-.153 * axes[:, 1] + .5 * np.array([-delta[1], delta[0]]))
        self.covariance = F @ self.covariance @ F.T + G @ np.diag(np.square([.012, .012, .003])) @ G.T
        self.pose[:2] += delta
        self.pose[2] = wrap(self.pose[2] + dt * sample.yaw_rate)
        self.time = time


def observe_native(ekf, sample, previous_steer):
    """Apply the original prediction and velocity, wheel and gyro corrections."""
    ekf.predict(sample.time, np.clip(sample.acceleration, -2, 2), previous_steer)
    ekf.speed_update(sample.forward_speed, 1, .04, "velocity")
    ekf.speed_update(sample.wheel_speed, 1, .15, "wheel")
    ekf.speed_update(sample.yaw_rate, np.tan(sample.steering) / WHEELBASE, .09, "gyro")


def propagate(x,a,steer,dt):
    px,py,yaw,v=x
    k=np.tan(steer)/WHEELBASE
    c,s=np.cos(yaw),np.sin(yaw)
    F=np.array([[1,0,-dt*v*s,dt*c],[0,1,dt*v*c,dt*s],[0,0,1,dt*k],[0,0,0,1]])
    return np.array([px+dt*v*c,py+dt*v*s,wrap(yaw+dt*v*k),v+dt*a]),F

class Filter:
    def __init__(self,start):
        self.x=np.r_[start,0.]
        self.P=np.diag(np.square([.018,.018,.013,.06]))
        self.t=0.
        self.innovations=[]

    def predict(self,t,a,steer):
        dt=t-self.t
        if not 0<=dt<=1:
            raise ValueError("non-monotone or stale timestamp")
        self.x,F=propagate(self.x,a,steer,dt)
        self.P=F@self.P@F.T+dt*np.diag(np.square([.033,.033,.06,.32]))
        self.t=t

    def update(self,innovation,H,std,kind):
        R=np.diag(np.square(std))
        S=H@self.P@H.T+R
        nis=float(innovation@np.linalg.solve(S,innovation))
        self.innovations.append((self.t,kind,nis,nis<=16))
        if nis>16:
            return False
        K=np.linalg.solve(S,H@self.P).T
        self.x+=K@innovation
        self.x[2]=wrap(self.x[2])
        A=np.eye(4)-K@H
        self.P=A@self.P@A.T+K@R@K.T
        self.P=(self.P+self.P.T)/2
        return True

    def speed_update(self,measured,coefficient,sigma,kind):
        H=np.array([[0.,0.,0.,coefficient]])
        return self.update(np.array([measured-coefficient*self.x[3]]),H,[sigma],kind)

    def pose_update(self,pose):
        innovation=pose-self.x[:3]
        innovation[2]=wrap(innovation[2])
        return self.update(innovation,np.eye(3,4),[.05,.05,.025],"scan")

class Anchor:
    """Trimmed point-to-point ICP against returns observed at the known launch pose."""
    def __init__(self,points,initial):
        self.tree=cKDTree(points@rot(initial[2]).T+initial[:2])

    def match(self,points,prior):
        pose=prior[:3].copy()
        if len(points)<12 or self.tree.n<12:
            return None
        for _ in range(8):
            world=points@rot(pose[2]).T+pose[:2]
            d,idx=self.tree.query(world)
            keep=d<=min(.20,max(.035,np.quantile(d,.65)))
            if keep.sum()<12:
                return None
            a,b=world[keep],self.tree.data[idx[keep]]
            ca,cb=a.mean(0),b.mean(0)
            u,s,vt=np.linalg.svd((a-ca).T@(b-cb))
            if s[1]<.01*s[0]:
                return None
            if np.linalg.det(vt.T@u.T)<0:
                vt[-1]*=-1
            R=vt.T@u.T
            yaw=np.arctan2(R[1,0],R[0,0])
            pose[:2]=R@(pose[:2]-ca)+cb
            pose[2]=wrap(pose[2]+yaw)
            if np.linalg.norm(ca-cb)<.0005 and abs(yaw)<.0004:
                break
        return pose

