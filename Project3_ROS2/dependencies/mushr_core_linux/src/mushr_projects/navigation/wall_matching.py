"""Register rear-axle LiDAR returns to surveyed track-edge segments."""
from dataclasses import dataclass

import numpy as np
from scipy.spatial import cKDTree

from mushr_projects.control.reference import wrap
from .estimation import rot


@dataclass(frozen=True)
class WallMatch:
    pose: np.ndarray
    axes: np.ndarray
    reason: str
    inliers: int
    overlap: float
    residual_m: float | None
    singular_values: list


class WallMatcher:
    """Prediction-seeded point-to-line registration against a fixed map, in metres."""
    search_radius = .14
    yaw_scale = 2.  # Scale rotation to displacement at a representative LiDAR range.

    def __init__(self, loops):
        starts = [np.asarray(loop, dtype=float) for loop in loops]
        self.start = np.vstack(starts)
        self.edge = np.vstack([np.roll(loop, -1, axis=0)-loop for loop in starts])
        self.length2 = np.sum(self.edge**2, axis=1)
        self.normal = self.edge[:, [1,0]] * [-1.,1.] / np.sqrt(self.length2[:,None])
        self.index = cKDTree(self.start+self.edge*.5)

    def correspond(self, points, pose):
        offsets = points @ rot(pose[2]).T
        world = offsets+pose[:2]
        _, nearby = self.index.query(world, k=min(6,self.index.n))
        delta = world[:,None,:]-self.start[nearby]
        edges = self.edge[nearby]
        t = np.clip(np.sum(delta*edges,axis=2)/self.length2[nearby],0.,1.)
        delta -= t[:,:,None]*edges
        distance2 = np.sum(delta**2,axis=2)
        row = np.arange(len(points))
        nearest = np.argmin(distance2,axis=1)
        keep = distance2[row,nearest] < self.search_radius**2
        normals = self.normal[nearby[row[keep],nearest[keep]]]
        residual = np.sum(delta[row[keep],nearest[keep]]*normals,axis=1)
        angular = np.sum(offsets[keep][:,[1,0]]*[-1.,1.]*normals,axis=1)/self.yaw_scale
        return residual, np.column_stack((normals,angular))

    def match(self, points, prior):
        pose = prior[:3].copy()
        scale = np.array([1.,1.,self.yaw_scale])
        eig = np.empty(0)
        axes = np.empty((0,3))
        rms = None
        for iteration in range(7):
            residual, jacobian = self.correspond(points,pose)
            n = len(residual)
            overlap = n/max(1,len(points))
            if n < 20 or overlap < .60:
                return WallMatch(pose,axes,"insufficient_overlap",n,overlap,rms,eig.tolist())
            # Huber weighting reduces the influence of unmatched obstacles near a wall.
            weight = np.minimum(1.,.024/np.maximum(abs(residual),1e-10))
            J = jacobian*np.sqrt(weight[:,None])
            eig, basis = np.linalg.eigh(J.T@J/n)
            observed = eig >= max(.035,.02*eig[-1])
            directions = basis[:,observed]
            axes = directions.T*scale
            rms = float(np.sqrt(np.mean(residual**2)))
            step = -directions @ ((directions.T @ (jacobian.T@(weight*residual)/n))/eig[observed])
            if np.linalg.norm(step)<.0005 or iteration==6:
                break
            pose += step/scale
            pose[2] = wrap(pose[2])
            delta = pose-prior[:3]
            delta[2] = wrap(delta[2])
            if np.linalg.norm(delta*scale) > .23:
                return WallMatch(pose,axes,"outside_prediction_gate",n,overlap,rms,eig.tolist())
        reason = "ok" if rms <= .036 else "high_residual"
        return WallMatch(pose,axes,reason,n,overlap,rms,eig.tolist())


def correct_wall(ekf, matcher, scan, points):
    """Match and gate the surveyed wall update in the observable subspace."""
    prior = ekf.x[:3].copy()
    covariance = np.diag(ekf.P)[:3].copy()
    match = matcher.match(points,prior)
    innovation = match.pose-prior
    innovation[2] = wrap(innovation[2])
    nis = None
    reason = match.reason
    if reason == "ok":
        H = np.column_stack((match.axes,np.zeros(len(match.axes))))
        accepted = ekf.update(match.axes@innovation,H,[.025]*len(H),"wall_scan")
        nis = ekf.innovations[-1][2]
        reason = "accepted" if accepted else "innovation_gate"
    return dict(time=float(scan.time), odometry_time=ekf.t,
                                predicted_pose=prior.tolist(), predicted_variance=covariance.tolist(),
                                posterior_pose=ekf.x[:3].tolist(), posterior_variance=np.diag(ekf.P)[:3].tolist(),
                                candidate_delta=innovation.tolist(), reason=reason, nis=nis,
                                inliers=match.inliers, overlap=match.overlap, residual_m=match.residual_m,
                                eigenvalues=match.singular_values, rank=len(match.axes))

