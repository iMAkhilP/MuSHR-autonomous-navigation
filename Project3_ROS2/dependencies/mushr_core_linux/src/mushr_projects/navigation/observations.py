"""Transport-neutral measurements expressed in SI units and simulation/mission seconds."""
from dataclasses import dataclass
import numpy as np

@dataclass(frozen=True)
class Odometry:
    time: float
    acceleration: float
    steering: float
    wheel_speed: float
    forward_speed: float
    lateral_speed: float
    yaw_rate: float

@dataclass(frozen=True)
class CameraObservation:
    time: float
    obstacle_visible: bool

@dataclass
class Scan:
    time: float
    directions: np.ndarray
    ranges: np.ndarray
    valid: np.ndarray
    free: np.ndarray
    origin: np.ndarray
    basis: np.ndarray
    maximum: float

    def rear_points(self):
        lengths = np.where(self.valid,self.ranges,self.maximum)
        return self.origin + (self.directions*lengths[:,None]) @ self.basis.T

