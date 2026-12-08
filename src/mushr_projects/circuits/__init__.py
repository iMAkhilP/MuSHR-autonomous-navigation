"""Closed reference geometry and signed corridor widths, in metres."""
from dataclasses import dataclass

import numpy as np
from scipy.interpolate import CubicSpline

from mushr_projects.control.reference import Reference, WHEELBASE, MAX_STEER_RATE



@dataclass(frozen=True)
class Course:
    ref: Reference
    right: np.ndarray
    left: np.ndarray
    lap_length: float
    start: float
    sector: bool


@dataclass(frozen=True)
class Circuit:
    source: np.ndarray
    ref: Reference
    widths: np.ndarray
    validation: dict
    cruise: np.ndarray | None = None
    sections: np.ndarray | None = None

    def course(self, laps=1, sector=None):
        if not isinstance(laps, int) or laps < 1:
            raise ValueError("A positive integer lap count is required")
        length = self.ref.s[-1]
        if sector is not None:
            start, extent = map(float, sector)
            if laps != 1 or not 0 <= start < length or not 1 <= extent <= length:
                raise ValueError("A sector needs a valid start, extent and one pass")
            # Interior samples follow the original spacing and allow a seam crossing.
            domain = np.r_[self.ref.s[:-1], self.ref.s + length]
            offsets = domain[(domain > start+.001) & (domain < start+extent-.001)]
            stations = np.r_[start, offsets, start+extent] % length
            xy = np.column_stack([np.interp(stations,self.ref.s,v) for v in self.ref.xy.T])
            widths = np.column_stack([np.interp(stations,self.ref.s,v) for v in self.widths.T])
        else:
            start = 0.
            xy = np.vstack([np.tile(self.ref.xy[:-1],(laps,1)),self.ref.xy[-1]])
            widths = np.vstack([np.tile(self.widths[:-1],(laps,1)),self.widths[-1]])
        speed = .65
        if self.cruise is not None:
            speed = (np.interp(stations,self.ref.s,self.cruise) if sector is not None else
                     np.r_[np.tile(self.cruise[:-1],laps),self.cruise[-1]])
        ref = Reference.from_xy(xy,speed)
        return Course(ref, widths[:,0], widths[:,1], length, start, sector is not None)


def load_circuit(name="technical_v1", *, total_width=None):
    if name != "technical_v1":
        raise ValueError(f"Unknown circuit {name}")
    from .technical import build_circuit
    return build_circuit(total_width)


def from_centerline(source, scale=1.0):
    """Build a periodic circuit from ordered x, y, right and left half-width samples."""
    source = np.asarray(source, dtype=float)
    if not np.isfinite(scale) or scale <= 0:
        raise ValueError("Scale must be finite and positive")
    if source.ndim != 2 or len(source) < 3 or source.shape[1] != 4 or not np.isfinite(source).all() or (source[:,2:]<=0).any():
        raise ValueError("Invalid centerline or half-widths")
    closed = np.vstack([source,source[0]])
    xy = scale*(closed[:,:2]-source[0,:2])
    chords = np.linalg.norm(np.diff(xy,axis=0),axis=1)
    if (chords < 1e-6).any():
        raise ValueError("Duplicate consecutive centerline vertices")
    knots = np.r_[0.,np.cumsum(chords)]
    curve = CubicSpline(knots,xy,bc_type="periodic")
    u = np.r_[np.concatenate([np.linspace(a,b,int(np.ceil((b-a)/.055)),endpoint=False)
                              for a,b in zip(knots,knots[1:])]),knots[-1]]
    smooth = curve(u)
    smooth[-1] = smooth[0]
    linear = np.column_stack([np.interp(u,knots,v) for v in xy.T])
    deviation = np.linalg.norm(smooth-linear,axis=1)
    # Check the spline advances along every chord. A negative projection means a foldback.
    edges = np.minimum(np.searchsorted(knots,u,side="right")-1,len(chords)-1)
    tangents = curve(u,1)
    units = np.diff(xy,axis=0)/chords[:,None]
    alignment = np.sum(tangents*units[edges],axis=1)/np.linalg.norm(tangents,axis=1)
    if alignment.min() <= 0.:
        raise ValueError(f"Source chord foldback at scaled parameter {u[alignment.argmin()]:.3f} m")
    ref = Reference.from_xy(smooth)
    angle = np.arctan(WHEELBASE*ref.curvature)
    rate = np.gradient(angle,ref.s)*ref.speed
    worst = int(np.argmax(abs(angle)))
    if abs(angle[worst]) > .256 or abs(rate).max() > MAX_STEER_RATE+1e-7 or deviation.max() > .03:
        raise ValueError(f"Invalid sampled circuit near s={ref.s[worst]:.3f}: steer={angle[worst]}, "
                         f"peak rate={abs(rate).max()}, chord deviation={deviation.max()}")
    widths = scale*np.column_stack([np.interp(u,knots,v) for v in closed[:,2:].T])
    return Circuit(source, ref, widths, dict(scale=scale,source_vertices=len(source),
                   source_closed_chords_m=knots[-1]/scale, scaled_length_m=ref.s[-1],
                   closing_chord_original_m=chords[-1]/scale, closure_error_m=np.linalg.norm(smooth[-1]-smooth[0]),
                   maximum_chord_deviation_m=deviation.max(), minimum_chord_tangent_cosine=alignment.min(),
                   minimum_radius_m=1/abs(ref.curvature[worst]),
                   maximum_steering_rad=abs(angle[worst]),critical_station_m=ref.s[worst],
                   maximum_steering_rate_rad_s=abs(rate).max(), heading_winding_rad=ref.yaw[-1]-ref.yaw[0]))
