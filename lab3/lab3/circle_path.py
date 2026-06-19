"""Circle path using timed motion. Base for figure-8. Fixed with ROS Clock."""
import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped

from .diff_drive_math import twist_to_wheel_speeds


class CirclePath(Node):
    def __init__(self):
        super().__init__('circle_path')

        self.declare_parameter("linear_speed", 0.3)
        self.declare_parameter("angular_speed", 0.3)
        self.declare_parameter("wheel_radius", 0.15)
        self.declare_parameter("wheel_separation", 0.7)
        self.declare_parameter("rate_hz", 20.0)

        self.pub = self.create_publisher(TwistStamped, "/cmd_vel", 10)

        v = float(self.get_parameter("linear_speed").value)
        w = float(self.get_parameter("angular_speed").value)
        dt = 1.0 / max(float(self.get_parameter("rate_hz").value), 1.0)

        wheel_r = float(self.get_parameter("wheel_radius").value)
        wheel_s = float(self.get_parameter("wheel_separation").value)
        wl, wr_val = twist_to_wheel_speeds(v, w, wheel_r, wheel_s)

        duration = 2.0 * math.pi / max(abs(w), 1e-6)
        self.get_logger().info(f"Circle: v={v:.2f}, w={w:.2f}, duration={duration:.2f}s (Sim Time) | wheel ω: L={wl:.2f}, R={wr_val:.2f}")

        msg = TwistStamped()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = v
        msg.twist.angular.z = w

        # Очікування синхронізації з годинником Gazebo
        self.get_logger().info("Waiting for clock sync from Gazebo...")
        while self.get_clock().now().nanoseconds == 0:
            rclpy.spin_once(self, timeout_sec=0.1)

        start_time = self.get_clock().now()
        duration_ros = rclpy.duration.Duration(seconds=duration)

        # Жорстка прив'язка до часу симуляції
        while (self.get_clock().now() - start_time) < duration_ros:
            msg.header.stamp = self.get_clock().now().to_msg()
            self.pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=dt)

        # Повна зупинка
        self.pub.publish(TwistStamped())
        self.get_logger().info("Circle complete.")


def main(args=None):
    rclpy.init(args=args)
    node = CirclePath()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()