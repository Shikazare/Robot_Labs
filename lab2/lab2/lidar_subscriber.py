import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

class LidarSubscriber(Node):
    def __init__(self):
        super().__init__('lidar_subscriber')
        self.subscription = self.create_subscription(LaserScan, '/lidar', self.lidar_callback, 10)

    def lidar_callback(self, msg):
        valid = [r for r in msg.ranges if msg.range_min < r < msg.range_max]
        if valid:
            self.get_logger().info(f'Min distance: {min(valid):.2f}m')

def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(LidarSubscriber())
    rclpy.shutdown()