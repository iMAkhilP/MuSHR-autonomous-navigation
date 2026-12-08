"""A closed, metre-scale course assembled from tangent- and curvature-matched elements."""
import json
import numpy as np
from mushr_projects.resources import ROOT
from scipy.integrate import cumulative_trapezoid

from mushr_projects.control.reference import Reference, WHEELBASE, MAX_STEER_RATE, MAX_ACCEL
from . import Circuit


def chicane(length, offset):
    t = np.linspace(0,1,int(np.ceil(length/.035))+1)
    return np.column_stack((length*t,offset*np.sin(np.pi*t)**4))


def esses(length, displacement):
    t = np.linspace(0,1,int(np.ceil(length/.035))+1)
    return np.column_stack((length*t,displacement*(t-np.sin(2*np.pi*t)/(2*np.pi))))


def turn(radius, degrees, ramp=.80):
    """Raised-cosine curvature entry and exit, with a constant-radius apex."""
    angle = np.deg2rad(degrees)
    length = radius*angle+ramp
    s = np.linspace(0,length,int(np.ceil(length/.025))+1)
    u = np.minimum(s,length-s)
    # Integral of the entry curvature 0.5*(1-cos(pi*s/ramp))/radius.
    entry = (u-ramp*np.sin(np.pi*np.minimum(u,ramp)/ramp)/np.pi)/(2*radius)
    heading = np.where(u<=ramp,entry,(u-.5*ramp)/radius)
    heading = np.where(s<=length/2,heading,angle-heading)
    tangent=np.column_stack((np.cos(heading),np.sin(heading)))
    return cumulative_trapezoid(tangent,s,axis=0,initial=0)


def rotation(angle):
    c,s=np.cos(angle),np.sin(angle)
    return np.array([[c,-s],[s,c]])


def segment_length(path):
    return np.linalg.norm(np.diff(path,axis=0),axis=1).sum()


def separation(xy, station, half_width):
    """Exact segment crossings and a conservative nonlocal spacing lower bound."""
    pts=xy[:-1]
    edges=np.diff(xy,axis=0)
    count=len(pts)
    minimum=np.inf
    def cross(a,b):
        return a[...,0]*b[...,1]-a[...,1]*b[...,0]
    for i in range(count-2):
        js=np.arange(i+2,count)
        if i==0:
            js=js[js<count-1]
        delta=pts[js]-pts[i]
        det=cross(edges[i],edges[js])
        usable=abs(det)>1e-12
        parallel = js[~usable]
        if len(parallel):
            collinear = abs(cross(pts[parallel]-pts[i],edges[i])) < 1e-12
            projections = (xy[parallel[:,None]+[0,1]]-pts[i]) @ edges[i]
            overlap = ((projections.min(axis=1) <= edges[i]@edges[i]) &
                       (projections.max(axis=1) >= 0.))
            if (collinear & overlap).any():
                raise ValueError(f"Overlapping centerline segments near {station[i]:.3f} m")
        j=js[usable]
        u=cross(delta[usable],edges[j])/det[usable]
        v=cross(delta[usable],edges[i])/det[usable]
        if ((u>=0)&(u<=1)&(v>=0)&(v<=1)).any():
            raise ValueError(f"Centerline crosses a nonadjacent segment near {station[i]:.3f} m")
        gap=station[js]-station[i]
        far=js[np.minimum(gap,station[-1]-gap)>4.5]
        if len(far):
            minimum=min(minimum,np.linalg.norm(pts[far]-pts[i],axis=1).min())
    # Account for endpoints in the interiors of sampled line segments.
    lower=minimum-2*np.max(np.linalg.norm(edges,axis=1))
    if lower<=2*half_width:
        raise ValueError(f"Nonlocal corridor separation only {lower:.3f} m")
    return float(lower)


def build_circuit(total_width=None):
    legs=[[(chicane(4.6,.35),"Chicane A",.72),
           (np.column_stack((np.linspace(0,.55,17),np.zeros(17))),"Link straight",.75),
           (chicane(3.7,-.21),"Chicane B",.66)],
          [(esses(5.6,2.7),"Flowing S",.80)],
          [(chicane(5.0,-.43),"Chicane C",.68)]]
    corners=[turn(1.45,120),turn(3.45,115),turn(1.52,125)]
    headings=np.deg2rad([0,120,235])
    directions=np.column_stack((np.cos(headings),np.sin(headings)))
    displacement=sum(rotation(h)@(sum(p[-1] for p,_,_ in leg)+q[-1])
                     for h,leg,q in zip(headings,legs,corners))
    fixed=sum(segment_length(p) for leg in legs for p,_,_ in leg)+sum(map(segment_length,corners))
    # Solve for the three tangents from XY closure and the desired lap length.
    straights=np.linalg.solve(np.vstack((directions.T,np.ones(3))),np.r_[-displacement,44.-fixed])
    if min(straights)<=.5:
        raise ValueError(f"Invalid tangent lengths {straights}")

    turns=["Tight corner 1","Fast sweeper","Tight corner 2"]
    xy=[np.zeros((1,2))]
    labels=["Chicane A"]
    caps=[.72]
    for i,h in enumerate(headings):
        d=straights[i]
        straight=np.column_stack((np.linspace(0,d,int(np.ceil(d/.035))+1),
                                  np.zeros(int(np.ceil(d/.035))+1)))
        for path,label,cap in [*legs[i],
                               (straight,["Braking straight","Sweeper approach","Return straight"][i],1.08),
                               (corners[i],turns[i],[.48,1.00,.50][i])]:
            xy.append(xy[-1][-1]+path[1:]@rotation(h).T)
            labels.extend([label]*(len(path)-1))
            caps.extend([cap]*(len(path)-1))
    xy=np.vstack(xy)
    closure=np.linalg.norm(xy[-1]-xy[0])
    if closure>1e-8:
        raise ValueError(f"Design failed to close by {closure:g} m")
    xy[-1]=xy[0]
    caps=np.asarray(caps)
    # A periodic speed envelope also looks backwards through the start/finish seam.
    triple=np.vstack((xy[:-1],xy[:-1],xy))
    speed=Reference.from_xy(triple,np.r_[caps[:-1],caps[:-1],caps]).speed
    n=len(xy)-1
    cruise=np.r_[speed[n:2*n],speed[n]]
    ref=Reference.from_xy(xy,cruise)
    steer=np.arctan(WHEELBASE*ref.curvature)
    slew=np.gradient(steer,ref.s)*ref.speed
    accel=np.diff(ref.speed**2)/(2*np.diff(ref.s))
    if total_width is None:
        total_width = json.loads((ROOT/"configs/circuits/technical_v1.json").read_text())["total_width_m"]
    if total_width not in (1.0, 2.1):
        raise ValueError("Technical V1 supports 1.00 m or 2.10 m total width")
    width = total_width / 2
    spacing=separation(xy,ref.s,width)
    seam_yaw=abs(np.arctan2(np.sin(ref.yaw[-1]-ref.yaw[0]),np.cos(ref.yaw[-1]-ref.yaw[0])))
    metrics=dict(name="technical_v1",length_m=ref.s[-1],closure_error_m=closure,
                 closure_heading_rad=seam_yaw,seam_curvature_difference_per_m=abs(ref.curvature[-1]-ref.curvature[0]),
                 max_adjacent_curvature_change_per_m=float(np.max(abs(np.diff(ref.curvature)))),
                 minimum_radius_m=1/max(abs(ref.curvature)),max_steering_rad=max(abs(steer)),
                 max_steering_slew_radps=max(abs(slew)),max_acceleration_mps2=max(accel),
                 max_braking_mps2=-min(accel),half_width_m=width,tangent_lengths_m=straights.tolist(),
                 nonlocal_separation_lower_bound_m=spacing,self_intersections=0,features={})
    labels=np.asarray(labels)
    for name in dict.fromkeys(labels):
        select=labels==name
        k=ref.curvature[select]
        metrics["features"][str(name)]=dict(start_m=ref.s[select][0],end_m=ref.s[select][-1],
                minimum_radius_m=float(1/max(abs(k))) if max(abs(k))>.01 else None,
                peak_speed_mps=max(ref.speed[select]),min_curvature_per_m=min(k),max_curvature_per_m=max(k))
    if (not 40<=ref.s[-1]<=50 or seam_yaw>.002 or abs(steer).max()>.256
            or abs(slew).max()>MAX_STEER_RATE or abs(accel).max()>MAX_ACCEL):
        raise ValueError(f"Infeasible technical circuit: {metrics}")
    widths=np.full((len(xy),2),width)
    return Circuit(np.column_stack((xy,widths)),ref,widths,metrics,cruise,labels)
