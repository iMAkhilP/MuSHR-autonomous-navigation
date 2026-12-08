"""Ordered circuit navigation with local occupancy and sensor-triggered bypasses."""
from dataclasses import replace


import numpy as np
from scipy.interpolate import BPoly
from scipy.spatial import cKDTree

from mushr_projects.control.reference import Reference, wrap
from .estimation import measured_twist, rot
from .mission import MissionController
from .planning import Grid, clear, plan
from .wall_matching import WallMatcher


def obstacles_for(course, count, seed):
    """Scene construction only. Nothing returned here is passed to the policy."""
    if count not in (1,2,3):
        raise ValueError("Choose one to three obstacles")
    ref = course.ref
    rng = np.random.default_rng(seed)
    chosen, objects = [], []
    length = min(ref.s[-1],course.lap_length)
    race_station = (course.start+ref.s) % course.lap_length
    outside_finish = np.minimum(race_station,course.lap_length-race_station)>=4.5
    launch_object = count >= 2 and not course.sector
    on_track = count - int(launch_object)
    for k in range(on_track):
        low = max(5., k*length/on_track)
        high = min(length-5., (k+1)*length/on_track, 12. if k==0 else length)
        candidates = np.flatnonzero(outside_finish & (ref.s>=low) & (ref.s<=high) & (abs(ref.curvature)<.08))
        for i in rng.permutation(candidates):
            if any(abs(ref.s[i]-ref.s[j])<4.5 or np.linalg.norm(ref.xy[i]-ref.xy[j])<2 for j in chosen):
                continue
            normal = np.array([-np.sin(ref.yaw[i]),np.cos(ref.yaw[i])])
            side = -1 if course.left[i]>=course.right[i] else 1
            x,y = ref.xy[i]+side*rng.uniform(.07,.10)*normal
            radius = rng.uniform(.085,.105)
            objects.append([f"circuit_{k}",float(x),float(y),radius,radius,"cylinder"])
            chosen.append(i)
            break
        else:
            raise ValueError("Sector lacks enough separated, straight and sufficiently wide obstacle sites")

    if launch_object:
        # The existing launch landmark must stay visible on the driving side of the wall.
        # Its shape and coordinates stay in the simulator scene, outside the policy.
        half_width = course.right[0]
        along = rng.uniform(.60,.75)
        across = -half_width*rng.uniform(.56,.61)
        x,y = ref.xy[0] + rot(ref.yaw[0]) @ [along,across]
        objects.append(["launch_corner",float(x),float(y),.23,.16*half_width,"box"])
    return objects


class RollingGrid(Grid):
    def recenter(self, xy):
        size = np.array(self.log.shape[::-1])
        shift = np.rint((xy-self.origin)/self.cell-size/2).astype(int)
        if np.max(abs(shift))*self.cell < 1.6:
            return
        self.origin += shift*self.cell
        high = self.origin+size*self.cell
        self.bounds = [self.origin[0],high[0],self.origin[1],high[1]]
        for a in (self.log,self.observed):
            a[:] = np.roll(a,(-shift[1],-shift[0]),axis=(0,1))
            for axis,amount in enumerate(shift[::-1]):
                if amount:
                    crop = [slice(None),slice(None)]
                    crop[axis] = slice(-amount,None) if amount>0 else slice(None,-amount)
                    a[tuple(crop)] = 0


class CircuitMission(MissionController):
    def __init__(self,*args,course,wall_faces=(),**kwargs):
        super().__init__(*args,**kwargs)
        self.course = course
        self.grid = RollingGrid(self.grid.bounds,self.grid.cell)
        self.progress_index = 0
        self.route_end = 0
        self.diverting = False
        self.events = []
        self.abort_reason = ""
        self.aborted = False
        self.still = self.blocked = 0.
        self.gyro_pose = self.initial.copy()
        self.last_time = 0.
        # Conditional on the surveyed launch pose, as in the configured experiments.
        self.twist_cov = np.zeros((3,3))
        self.scan_fixes = 0
        self.wall_matcher = WallMatcher(wall_faces) if len(wall_faces) else None
        self.wall_fixes = 0
        self.launch_scan_points = None
        self.scan_diagnostic = None

    def observe_odometry(self,sample):
        # Independent integrity check from the measured IMU yaw rate and body velocities.
        dt = sample.time-self.last_time
        delta, axes = measured_twist(sample,self.gyro_pose[2],dt)
        F = np.eye(3)
        F[:2,2] = [-delta[1],delta[0]]
        # Independent per-sample velocity and yaw-rate noise from Instruments.native.
        G = np.eye(3)*dt
        G[:2,:2] = dt*axes
        G[:2,2] = dt*(-.153*axes[:,1] + .5*np.array([-delta[1],delta[0]]))
        self.twist_cov = F@self.twist_cov@F.T + G@np.diag(np.square([.012,.012,.003]))@G.T
        self.gyro_pose[:2] += delta
        self.gyro_pose[2] = wrap(self.gyro_pose[2]+dt*sample.yaw_rate)
        self.last_time = sample.time
        super().observe_odometry(sample)

    def observe_scan(self,scan):
        self.grid.recenter(self.ekf.x[:2])
        before = len(self.ekf.innovations)
        timing = super().observe_scan(scan)
        if any(k=="scan" and accepted for _,k,_,accepted in self.ekf.innovations[before:]):
            self.scan_fixes += 1
        return timing

    def correct_scan(self, scan):
        if self.launch_scan_points is None:
            self.launch_scan_points = len(self.safety_points)
        if self.wall_matcher is None:
            super().correct_scan(scan)
            return
        prior = self.ekf.x[:3].copy()
        covariance = np.diag(self.ekf.P)[:3].copy()
        match = self.wall_matcher.match(self.safety_points,prior)
        innovation = match.pose-prior
        innovation[2] = wrap(innovation[2])
        nis = None
        reason = match.reason
        if reason == "ok":
            H = np.column_stack((match.axes,np.zeros(len(match.axes))))
            accepted = self.ekf.update(match.axes@innovation,H,[.025]*len(H),"wall_scan")
            nis = self.ekf.innovations[-1][2]
            reason = "accepted" if accepted else "innovation_gate"
            self.wall_fixes += int(accepted)
        self.scan_diagnostic = dict(time=float(scan.time), odometry_time=self.ekf.t,
                                    predicted_pose=prior.tolist(), predicted_variance=covariance.tolist(),
                                    posterior_pose=self.ekf.x[:3].tolist(), posterior_variance=np.diag(self.ekf.P)[:3].tolist(),
                                    candidate_delta=innovation.tolist(), reason=reason, nis=nis,
                                    inliers=match.inliers, overlap=match.overlap, residual_m=match.residual_m,
                                    eigenvalues=match.singular_values, rank=len(match.axes))

    def terminal_enabled(self):
        return self.course.ref.s[-1]-self.course.ref.s[self.progress_index]<.25

    def inside(self,ref):
        """Project each footprint corner onto the active local branch of the corridor."""
        center = self.course.ref
        s = center.s[self.progress_index]
        start,end = np.searchsorted(center.s,[s-2,s+12])
        xy = center.xy[start:end]
        tree = cKDTree(xy)
        c,sn = np.cos(ref.yaw),np.sin(ref.yaw)
        for length in (-.10,.39):
            for width in (-.17,.17):
                corners = ref.xy+np.column_stack((length*c-width*sn,length*sn+width*c))
                _,idx = tree.query(corners)
                idx += start
                delta = corners-center.xy[idx]
                d = -delta[:,0]*np.sin(center.yaw[idx])+delta[:,1]*np.cos(center.yaw[idx])
                if ((d>self.course.left[idx])|(d < -self.course.right[idx])).any():
                    return False
        return True

    def event(self,name,**data):
        self.events.append(dict(time=self.native.time,station=self.course.ref.s[self.progress_index],
                                event=name,**data))

    def corridor_bypass(self, pose, end, *, recover=False):
        """Try offsets along the active branch when a chord would cut the next corner."""
        center = self.course.ref
        i = self.progress_index
        station = center.s[i:end+1]
        if len(station) < 4 or station[-1] - station[0] < 2.:
            return None
        tangent = np.array([np.cos(center.yaw[i]), np.sin(center.yaw[i])])
        normal = np.column_stack((-np.sin(center.yaw[i:end+1]), np.cos(center.yaw[i:end+1])))
        offset = (pose[:2] - center.xy[i]) @ normal[0]
        start = np.clip((pose[:2] - center.xy[i]) @ tangent, -.04, .04)
        s = station - station[0]
        s[0] = min(start, .5 * s[1])
        angle = wrap(pose[2] - center.yaw[i])
        if abs(angle) > .8:
            return None
        slope = (1 - center.curvature[i] * offset) * np.tan(angle)
        def checked(profile):
            xy = center.xy[i:end+1] + normal * profile(s)[:,None]
            xy[0] = pose[:2]
            try:
                candidate = Reference.from_xy(xy, self.cruise_speed)
            except ValueError:
                return None
            if self.inside(candidate) and clear(candidate, self.grid):
                return candidate
            return None
        if recover:
            # A localization correction can move the estimate off a clear reference.
            # Rejoin along its curvature, without cutting across a physical corner.
            profile = BPoly.from_derivatives([s[0],s[-1]], [[offset,slope,0],[0,0,0]])
            return checked(profile)

        evidence = self.grid.obstacles()
        if not len(evidence):
            return None
        distance, indices = cKDTree(center.xy[i:end+1]).query(evidence)
        relevant = (distance < .40) & (indices > 0) & (indices < len(s)-1)
        if not relevant.any():
            return None
        # Stay laterally clear across the measured obstacle, including the nose,
        # rear overhang and the surface that an approaching scan cannot see yet.
        occupied_s = s[indices[relevant]]
        enter = max(s[0] + .4, occupied_s.min() - 1.0)
        leave = occupied_s.max() + .8
        if leave <= enter or leave > s[-1] - 1.2:
            return None
        knots = [s[0], enter, leave, s[-1]]
        for width in (.54, -.54, .64, -.64, .44, -.44):
            profile = BPoly.from_derivatives(knots, [[offset,slope,0], [width,0,0],
                                                     [width,0,0], [0,0,0]])
            candidate = checked(profile)
            if candidate is not None:
                return candidate
        return None

    def select_route(self,x,goal):
        center = self.course.ref
        i = self.progress_index
        station = center.s[i]
        # Keep a valid bypass until its downstream join, then resume ordered centerline tracking.
        if (self.diverting and self.nearest>=len(self.reference.s)-4
                and np.linalg.norm(x[:2]-self.reference.xy[-1])<.15):
            self.event("rejoined", lateral_m=float(np.linalg.norm(x[:2]-center.xy[i])))
            self.diverting = False
            self.reference = None
        if self.diverting and clear(self.reference,self.grid,self.nearest):
            return False
        end = min(len(center.s),np.searchsorted(center.s,station+4.6)+1)
        near_center = np.linalg.norm(x[:2]-center.xy[i])<.12
        nominal_clear = clear(center,self.grid,i,end)
        if nominal_clear and not self.diverting and near_center:
            if self.reference is not None and not self.diverting and (self.route_end==len(center.s) or self.route_end-i>55):
                return False
            end = min(len(center.s),np.searchsorted(center.s,station+8.)+1)
            start = min(i,len(center.s)-3)
            a = slice(start,end)
            self.reference = Reference(center.xy[a],center.s[a]-center.s[start],center.yaw[a],
                                       center.speed[a],center.curvature[a])
            self.nearest,self.route_end,self.diverting = 0,end,False
            return True
        if nominal_clear and not near_center:
            for distance in (3., 4.5, 6.):
                j = min(len(center.s)-1, np.searchsorted(center.s,station+distance))
                connector = self.corridor_bypass(x, j, recover=True)
                if connector is not None:
                    self.reference,self.nearest,self.diverting = connector,0,True
                    self.event("recovery_connector",join_station=center.s[j],
                               occupied_cells=len(self.grid.obstacles()))
                    return True
        # Goal downstream of the occupied centerline. Candidate validation checks both map and corridor.
        for distance in (8.5,7.,6.):
            j=min(len(center.s)-1,np.searchsorted(center.s,station+distance))
            target = [*center.xy[j],center.yaw[j]]
            bypass = self.corridor_bypass(x, j)
            if bypass is None:
                bypass = plan(x[:3],target,self.grid,self.cruise_speed,admissible=self.inside,
                              offsets=(0,.42,-.42,.48,-.48,.36,-.36,.54,-.54))
            if bypass is not None:
                self.reference,self.nearest,self.diverting = bypass,0,True
                self.event("recovery_connector" if nominal_clear else "obstructed_bypass",
                           join_station=center.s[j],occupied_cells=len(self.grid.obstacles()))
                return True
        self.reference,self.diverting = None,False
        return True

    def decide(self,time,*,check_route):
        self.progress_index = self.course.ref.nearest(self.ekf.x,self.progress_index)
        discrepancy = np.linalg.norm(self.ekf.x[:2]-self.gyro_pose[:2])
        i = self.progress_index
        ref = self.course.ref
        normal = np.array([-np.sin(ref.yaw[i]),np.cos(ref.yaw[i])])
        lateral = normal@(self.ekf.x[:2]-ref.xy[i])
        margin = min(self.course.left[i]-lateral,self.course.right[i]+lateral)-.17
        disagreement = abs(normal@(self.ekf.x[:2]-self.gyro_pose[:2]))
        uncertainty = 2*np.sqrt(max(0.,normal@self.twist_cov[:2,:2]@normal))
        if not self.abort_reason:
            if disagreement+uncertainty >= margin:
                self.abort_reason = "relative localization uncertainty exhausts lateral corridor clearance"
            elif discrepancy > min(self.course.left[i],self.course.right[i]):
                self.abort_reason = "relative position estimates disagree by over a corridor half-width"
            elif self.blocked>=1.5:
                self.abort_reason = "no safe downstream path"
            if self.abort_reason:
                self.event("safe_stop",reason=self.abort_reason,odometry_disagreement_m=discrepancy,
                           lateral_disagreement_m=disagreement,two_sigma_m=uncertainty,
                           available_margin_m=margin,accepted_launch_scan_updates=self.scan_fixes,
                           accepted_wall_scan_updates=self.wall_fixes)
        decision = super().decide(time,check_route=check_route and not self.abort_reason)
        self.blocked = self.blocked+self.dt if decision.status in ("blocked","emergency") else 0.
        if self.abort_reason:
            self.finished = False
            self.still = self.still+self.dt if abs(self.native.forward_speed)<.045 else 0.
            self.aborted = self.still>=1.
            return replace(decision,drive=False,finished=False,status="safe_stop",reason=self.abort_reason)
        return decision



