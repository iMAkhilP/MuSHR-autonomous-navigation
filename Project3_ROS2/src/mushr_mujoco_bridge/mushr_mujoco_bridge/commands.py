"""Stamped Ackermann input and conversion to Plant.command."""
from dataclasses import dataclass
from math import isfinite


@dataclass(frozen=True)
class Drive:
    stamp_ns: int
    received_ns: int
    sequence: int
    speed: float
    steering: float
    acceleration: float
    steering_rate: float
    jerk: float

    @classmethod
    def from_message(cls, message, received_ns, sequence):
        time, drive = message.header.stamp, message.drive
        return cls(
            time.sec * 1_000_000_000 + time.nanosec, received_ns, sequence,
            drive.speed, drive.steering_angle, drive.acceleration,
            drive.steering_angle_velocity, drive.jerk,
        )

    def invalid_reason(self, now_ns, epoch_ns, last_stamp_ns, timeout_ns):
        if not all(map(isfinite, (
            self.speed, self.steering, self.acceleration, self.steering_rate, self.jerk,
        ))):
            return "nonfinite"
        if self.acceleration < 0 or self.steering_rate < 0:
            return "negative_limit"
        if self.jerk != 0:
            return "unsupported_jerk_limit"
        if self.stamp_ns < epoch_ns:
            return "previous_epoch"
        if self.stamp_ns > now_ns:
            return "future_stamp"
        if now_ns - self.stamp_ns >= timeout_ns:
            return "stale_stamp"
        if self.stamp_ns <= last_stamp_ns:
            return "out_of_order"
        return ""

    def expired(self, now_ns, wall_ns, timeout_ns):
        return now_ns - self.stamp_ns >= timeout_ns or wall_ns - self.received_ns >= timeout_ns

    def apply(self, plant, period, target_speed, steering_command):
        target = bounded(self.speed, plant.speed_limit)
        acceleration_limit = min(self.acceleration or plant.accel_limit, plant.accel_limit)
        acceleration = bounded((target - target_speed) / period, acceleration_limit)
        steering_limit = min(self.steering_rate or plant.steer_rate, plant.steer_rate) * period
        steering = steering_command + bounded(self.steering - steering_command, steering_limit)
        plant.command(acceleration, steering, period)
        return acceleration, target


def bounded(value, magnitude):
    return min(max(value, -magnitude), magnitude)
