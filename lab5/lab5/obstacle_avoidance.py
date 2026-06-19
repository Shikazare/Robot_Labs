"""Obstacle avoidance - STUDENT TASK completed.

Implemented: Potential Fields Algorithm.
Subscribes to /scan and /odom, publishes to /cmd_vel.
"""
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan

class ObstacleAvoidanceNode(Node):
    def __init__(self):
        super().__init__("obstacle_avoidance")

        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("cmd_vel_topic", "/cmd_vel")
        self.declare_parameter("goal_x", 3.0)
        self.declare_parameter("goal_y", 3.0)
        
        # Використовуємо час симуляції для уникнення розсинхронізації
        # self.declare_parameter("use_sim_time", True)

        scan_topic = self.get_parameter("scan_topic").value
        odom_topic = self.get_parameter("odom_topic").value
        cmd_topic = self.get_parameter("cmd_vel_topic").value

        self.goal_x = float(self.get_parameter("goal_x").value)
        self.goal_y = float(self.get_parameter("goal_y").value)

        self.create_subscription(LaserScan, scan_topic, self.scan_callback, 10)
        self.create_subscription(Odometry, odom_topic, self.odom_callback, 10)
        self.pub_cmd = self.create_publisher(TwistStamped, cmd_topic, 10)

        # State Variables (Стан робота)
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.scan_data = None
        
        # Potential Field Constants (Відкалібровані)
        self.k_att = 1.0     # Трохи збільшуємо тягу до цілі (було 0.8)
        self.k_rep = 0.015   # Різко зменшуємо силу відштовхування (було 0.04)
        self.d_safe = 0.45   # Звужуємо горизонт страху (було 0.8)
        self.max_v = 0.22    
        self.max_w = 1.5

        # Control loop at 10 Hz
        self.timer = self.create_timer(0.1, self.control_loop)
        self.get_logger().info(f"Obstacle Avoidance active. Goal: ({self.goal_x}, {self.goal_y})")

    def odom_callback(self, msg: Odometry):
        # Витягуємо координати та перетворюємо кватерніон у радіани (Yaw)
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.yaw = math.atan2(siny_cosp, cosy_cosp)

    def scan_callback(self, msg: LaserScan):
        self.scan_data = msg

    def control_loop(self):
        if self.scan_data is None:
            return

        # 1. ATTRACTIVE FORCE (Притягання до цілі)
        dx = self.goal_x - self.x
        dy = self.goal_y - self.y
        dist_to_goal = math.hypot(dx, dy)

        if dist_to_goal < 0.2:
            self.get_logger().info("Goal Reached!", once=True)
            self.stop_robot()
            return

        f_att_x = self.k_att * dx
        f_att_y = self.k_att * dy

        # 2. REPULSIVE FORCE (Відштовхування від лідара)
        f_rep_x = 0.0
        f_rep_y = 0.0

        angle_min = self.scan_data.angle_min
        angle_inc = self.scan_data.angle_increment

        for i, r in enumerate(self.scan_data.ranges):
            # Ігноруємо сліпі зони та об'єкти поза зоною d_safe
            if math.isinf(r) or math.isnan(r) or r > self.d_safe or r < self.scan_data.range_min:
                continue
            
            # Розрахунок глобального кута променя
            ray_angle = self.yaw + angle_min + i * angle_inc
            
            # Формула сили відштовхування: F = k * (1/r - 1/d_safe) * (1/r^2)
            rep_mag = self.k_rep * (1.0 / r - 1.0 / self.d_safe) * (1.0 / (r ** 2))
            
            # Вектор сили спрямований ВІД перешкоди (тому мінус)
            f_rep_x -= rep_mag * math.cos(ray_angle)
            f_rep_y -= rep_mag * math.sin(ray_angle)

        # 3. TOTAL FORCE VECTOR (Сумарний вектор)
        f_total_x = f_att_x + f_rep_x
        f_total_y = f_att_y + f_rep_y

        # 4. KINEMATICS CONVERSION (Перетворення вектора на швидкості коліс)
        target_yaw = math.atan2(f_total_y, f_total_x)
        
        # Нормалізація кутової похибки в межах [-pi, pi]
        yaw_error = target_yaw - self.yaw
        yaw_error = math.atan2(math.sin(yaw_error), math.cos(yaw_error))

        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = 'base_link'

        # P-контролер кутової швидкості
        w = 2.0 * yaw_error
        cmd.twist.angular.z = max(min(w, self.max_w), -self.max_w)

        # P-контролер лінійної швидкості (Гальмуємо, якщо треба різко повернути)
        v = 0.5 * math.hypot(f_total_x, f_total_y) * max(0.0, math.cos(yaw_error))
        cmd.twist.linear.x = max(min(v, self.max_v), 0.0)

        self.pub_cmd.publish(cmd)

    def stop_robot(self):
        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = 'base_link'
        self.pub_cmd.publish(cmd)

def main(args=None):
    rclpy.init(args=args)
    node = ObstacleAvoidanceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()