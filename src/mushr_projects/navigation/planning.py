"""Scan evidence grid and a forward quintic route lattice for corridor navigation."""
import numpy as np
from scipy.interpolate import BPoly
from scipy.ndimage import distance_transform_edt
from mushr_projects.control import Reference
from .estimation import rot

class Grid:
    def __init__(self,bounds=(-2,10,-4,4),cell=.08):
        self.bounds=bounds
        self.cell=cell
        self.origin=np.array(bounds[::2],float)
        dims=np.ceil((np.array(bounds[1::2])-self.origin)/cell).astype(int)
        self.log=np.zeros(tuple(dims[::-1]),np.float32)
        self.observed=np.zeros_like(self.log,bool)

    def cells(self,points):
        ij=np.floor((points-self.origin)/self.cell).astype(int)
        valid=np.all((ij>=0)&(ij<self.log.shape[::-1]),axis=1)
        return np.unique(ij[valid,1]*self.log.shape[1]+ij[valid,0])

    def integrate(self,scan,pose):
        usable=scan.valid|scan.free
        tip=scan.rear_points()[usable,:2]@rot(pose[2]).T+pose[:2]
        origin=scan.origin[:2]@rot(pose[2]).T+pose[:2]
        if not len(tip):
            return
        steps=int(np.ceil(scan.maximum/(self.cell*.6)))
        rays=origin+(tip-origin)[:,None,:]*np.arange(steps)[None,:,None]/steps
        free=self.cells(rays.reshape(-1,2))
        hit=self.cells(tip[scan.valid[usable]])
        self.log.flat[free]-=1.
        self.log.flat[hit]+=3.6
        self.observed.flat[free]=self.observed.flat[hit]=True
        np.clip(self.log,-2,4,out=self.log)

    def obstacles(self):
        y,x=np.where(self.log>.7)
        return self.origin+(np.column_stack((x,y))+.5)*self.cell

    def inflated(self,radius):
        return distance_transform_edt(self.log<=.7)*self.cell<=radius if (self.log>.7).any() else np.zeros_like(self.observed)

def clear(ref,grid,index=0,end=None):
    xy,yaw=ref.xy[index:end],ref.yaw[index:end]
    if not len(xy):
        return True
    # Circumscribed cell radius, path-sampling allowance and tracking margin.
    margin=.5*np.sqrt(2)*grid.cell+.065
    c,s=np.cos(yaw),np.sin(yaw)
    obstacles=grid.obstacles()
    for x in [-.08-margin,.37+margin]:
        for y in [-.145-margin,.145+margin]:
            corners=xy+np.column_stack((c*x-s*y,s*x+c*y))
            if np.any(corners<np.array(grid.bounds[::2])) or np.any(corners>np.array(grid.bounds[1::2])):
                return False
    if len(obstacles):
        dx=obstacles[:,None,0]-xy[:,0]
        dy=obstacles[:,None,1]-xy[:,1]
        forward=dx*c+dy*s
        return not ((forward>=-.08-margin)&(forward<=.37+margin)&(abs(-dx*s+dy*c)<=.145+margin)).any()
    return True

def plan(start,goal,grid,speed,*,admissible=None,offsets=(0,.65,-.65,.95,-.95,1.3,-1.3,1.65,-1.65)):
    """Adapt PythonRobotics quintic endpoint primitives to route-aligned distances."""
    vec=np.asarray(goal[:2])-start[:2]
    length=np.linalg.norm(vec)
    if length<.06:
        return None
    bearing=np.arctan2(vec[1],vec[0])
    angles=np.array([start[2],goal[2]])-bearing
    if np.any(np.cos(angles)<.3):
        return None
    sample=np.linspace(0,length,max(8,int(np.ceil(length/.04))+1))
    end_slopes=np.tan(angles)
    for offset in offsets:
        for middle in ((.5,) if offset==0 else (.5,.38,.62)):
            # y, dy/ds, d²y/ds² match at both quintic joins.
            poly=BPoly.from_derivatives([0,middle*length,length],
                     [[0,end_slopes[0],0],[offset,0,0],[0,end_slopes[1],0]])
            xy=np.column_stack([sample,poly(sample)])@rot(bearing).T+start[:2]
            try:
                ref=Reference.from_xy(xy,speed)
            except ValueError:
                continue
            if clear(ref,grid) and (admissible is None or admissible(ref)):
                return ref
    # Short turning connections need nonzero endpoint curvature. A cubic
    # Hermite connector enforces the two headings without an artificial
    # parallel tangent at the midpoint. Use the same steering/footprint tests.
    tangents=np.column_stack((np.cos([start[2],goal[2]]),np.sin([start[2],goal[2]])))
    for scale in (1.,.8,1.2,1.45):
        endpoints=[[np.asarray(p[:2]),tangent*length*scale] for p,tangent in zip((start,goal),tangents)]
        xy=BPoly.from_derivatives([0,1],endpoints)(sample/length)
        try:
            ref=Reference.from_xy(xy,speed)
        except ValueError:
            continue
        if clear(ref,grid) and (admissible is None or admissible(ref)):
            return ref
    return None

