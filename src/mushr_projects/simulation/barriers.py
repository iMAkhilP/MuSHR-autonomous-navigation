"""Closed track-edge solids shared by scene construction and physical replay."""
from dataclasses import dataclass

import mujoco
import numpy as np


@dataclass(frozen=True)
class BarrierLoop:
    side: str
    inner: list
    outer: list
    height: float = .40
    overlap_m: float = 0.

    def install(self, spec):
        """Adjacent convex prisms share their full end face, including at the seam."""
        inner, outer = np.asarray(self.inner), np.asarray(self.outer)
        if inner.shape != outer.shape or inner.ndim != 2 or inner.shape[1] != 2 or len(inner) < 3:
            raise ValueError("Invalid boundary vertices")
        names = []
        for i in range(len(inner)):
            j = (i + 1) % len(inner)
            footprint = np.array([inner[i], inner[j], outer[j], outer[i]])
            # MuJoCo compiles local mesh vertices to floats. A submillimetre lap
            # at each joint closes rounding cracks for rays exactly on an end face.
            for a,b in ((0,1),(3,2)):
                edge = footprint[b] - footprint[a]
                overlap = self.overlap_m * edge / np.linalg.norm(edge)
                footprint[a] -= overlap
                footprint[b] += overlap
            center = footprint.mean(axis=0)
            local = footprint - center
            vertices = np.vstack([np.column_stack((local, np.full(4,z))) for z in (0., self.height)])
            name = f"edge_{self.side}_{i}"
            spec.add_mesh(name=name, uservert=vertices.ravel())
            color = (.40,.50,.58,1.) if i//4 % 2 else (.76,.80,.84,1.)
            spec.worldbody.add_geom(name=name, type=mujoco.mjtGeom.mjGEOM_MESH, meshname=name,
                                    pos=[*center,0.], rgba=color, group=1, contype=1, conaffinity=1)
            names.append(name)
        return names


def circuit_barriers(circuit, spacing=.16, thickness=.06):
    ref = circuit.ref
    stations = np.linspace(0., ref.s[-1], int(np.ceil(ref.s[-1]/spacing)), endpoint=False)
    xy = np.column_stack([np.interp(stations,ref.s,column) for column in ref.xy.T])
    yaw = np.interp(stations,ref.s,ref.yaw)
    normal = np.column_stack((-np.sin(yaw), np.cos(yaw)))
    barriers = []
    for side,sign,column in (("left",1,1),("right",-1,0)):
        distance = np.interp(stations,ref.s,circuit.widths[:,column])[:,None]
        inner = xy + sign*normal*distance
        outer = xy + sign*normal*(distance + thickness)
        barriers.append(BarrierLoop(side,inner.tolist(),outer.tolist(),overlap_m=.0005))
    return barriers
