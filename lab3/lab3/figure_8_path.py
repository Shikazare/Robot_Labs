"""Figure-8 path - STUDENT TASK.

You have square_path.py and circle_path.py as base.
Implement a figure-8: two circles, first turning left, then turning right.

Hint: A figure-8 = circle left + circle right. Use the same timed motion
as circle_path (linear.x + angular.z for duration = 2*pi/|w|).
"""
"""Figure-8 path - STUDENT TASK completed with ROS Clock sync."""
import time
import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped

from .diff_drive_math import twist_to_wheel_speeds

class Figure8Path(Node):
    def __init__(self):
        super().__init__('figure_8_path')

        # Знижено лінійну швидкість до 0.2 м/с, щоб не перевищувати ліміти TurtleBot3 (0.22 м/с)
        self.declare_parameter("linear_speed", 0.2)
        self.declare_parameter("angular_speed", 0.3)
        self.declare_parameter("wheel_radius", 0.15)
        self.declare_parameter("wheel_separation", 0.7)
        self.declare_parameter("rate_hz", 20.0)

        self.pub = self.create_publisher(TwistStamped, "/cmd_vel", 10)

        v = float(self.get_parameter("linear_speed").value)
        w = float(self.get_parameter("angular_speed").value)
        dt = 1.0 / max(float(self.get_parameter("rate_hz").value), 1.0)

        # Очікування синхронізації з годинником Gazebo
        self.get_logger().info("Waiting for clock sync from Gazebo...")
        while self.get_clock().now().nanoseconds == 0:
            rclpy.spin_once(self, timeout_sec=0.1)

        # Коло вліво (Circle Left)
        self.get_logger().info("Starting First Circle (Left)...")
        self.drive_circle(v, abs(w), dt)

        # Коло вправо (Circle Right)
        self.get_logger().info("Starting Second Circle (Right)...")
        self.drive_circle(v, -abs(w), dt)

        # Зупинка (Stop)
        self.pub.publish(TwistStamped())
        self.get_logger().info("Figure-8 complete.")

    def drive_circle(self, v, w, dt):
        duration = 2.0 * math.pi / max(abs(w), 1e-6)
        
        wheel_r = float(self.get_parameter("wheel_radius").value)
        wheel_s = float(self.get_parameter("wheel_separation").value)
        wl, wr_val = twist_to_wheel_speeds(v, w, wheel_r, wheel_s)
        self.get_logger().info(f"Driving: v={v:.2f}, w={w:.2f}, duration={duration:.2f}s (Sim Time)")

        msg = TwistStamped()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = v
        msg.twist.angular.z = w

        # Використовуємо ROS Time замість Python Wall Time
        start_time = self.get_clock().now()
        duration_ros = rclpy.duration.Duration(seconds=duration)

        while (self.get_clock().now() - start_time) < duration_ros:
            msg.header.stamp = self.get_clock().now().to_msg()
            self.pub.publish(msg)
            # spin_once критично важливий для отримання оновлень часу від симулятора
            rclpy.spin_once(self, timeout_sec=0.01) 
            time.sleep(dt)

def main(args=None):
    rclpy.init(args=args)
    node = Figure8Path()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()