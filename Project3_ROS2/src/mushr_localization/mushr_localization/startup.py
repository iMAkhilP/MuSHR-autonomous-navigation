"""Launch-time discovery barrier for a surveyed simulator start."""
from time import monotonic

import rclpy


def main():
    required = {
        "/joint_states": {"wheel_odometry", "localization"},
        "/imu/data": {"wheel_odometry", "localization"},
        "/imu/velocity": {"wheel_odometry", "localization"},
        "/wheel/odometry": {"localization"},
        "/scan": {"localization"},
        "/tf_static": {"localization"},
        "/camera/image_raw": {"rgb_perception"},
        "/camera/camera_info": {"rgb_perception"},
    }
    rclpy.init()
    node = rclpy.create_node("mushr_startup_check", start_parameter_services=False)
    try:
        deadline = monotonic() + 40.
        missing = {}
        while rclpy.ok() and monotonic() < deadline:
            missing = {
                topic: required_nodes - {info.node_name for info in node.get_subscriptions_info_by_topic(topic)}
                for topic, required_nodes in required.items()
            }
            if not any(missing.values()):
                print("Localization, raw odometry and RGB subscribers are ready.", flush=True)
                return 0
            rclpy.spin_once(node, timeout_sec=.1)
        node.get_logger().error(f"Missing subscriptions: {missing}")
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
