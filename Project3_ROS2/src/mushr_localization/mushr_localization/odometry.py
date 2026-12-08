"""ROS adapter for standalone circuit integrity odometry."""
from dataclasses import asdict

from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster

from mushr_projects.navigation.estimation import DeadReckoning

from .transport import Component, odometry, spin, tf, twist_covariance, twist_sample


class WheelOdometry(Component):
    def __init__(self):
        super().__init__("wheel_odometry", .10)
        self.dead_reckoning = DeadReckoning([0., 0., 0.])
        self.latest = None
        self.blocked = False
        self.native_inputs()
        self.pub = self.create_publisher(Odometry, "/wheel/odometry", 50)
        self.broadcaster = TransformBroadcaster(self)

    def ready(self):
        return (super().ready() and self.radius is not None and
                (self.latest is not None or self.has_epoch_native()))

    def on_epoch(self):
        self.latest = None
        self.blocked = False

    def process(self, ns, bucket):
        sample = self.native(ns, bucket)
        if sample is None or self.blocked:
            return
        dr = self.dead_reckoning
        if self.latest is None:
            dr.time = sample.time
        else:
            gap = ns - self.latest
            self.count("missing_native_slots", max(0, round(gap / 100_000_000) - 1))
            if gap > self.max_gap_ns:
                self.blocked = True
                self.count("gap_requires_epoch")
                return
        dr.observe(sample)
        if self.trace_file:
            self.trace(ns, "native", sample=asdict(sample))
        self.latest = ns
        self.count("processed_native")
        self.pub.publish(odometry(ns, self.odom_frame, self.base, dr.pose, dr.covariance,
                                  twist_sample(sample), twist_covariance()))
        self.broadcaster.sendTransform(tf(ns, self.odom_frame, self.base, dr.pose))


def main(args=None):
    spin(WheelOdometry, args)
