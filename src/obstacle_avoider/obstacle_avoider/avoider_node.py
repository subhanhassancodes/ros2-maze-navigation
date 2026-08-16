import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TwistStamped


class ObstacleAvoider(Node):
    def __init__(self):
        super().__init__('obstacle_avoider')
        self.publisher = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.subscription = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.linear_speed = 0.18
        self.angular_speed = 0.8
        self.obstacle_distance = 0.5
        self.get_logger().info('Obstacle Avoider node started')

    def scan_callback(self, msg):
        front_ranges = msg.ranges[-15:] + msg.ranges[:15]
        front_ranges = [r for r in front_ranges if r > 0.0]
        min_dist = min(front_ranges) if front_ranges else None
        self.get_logger().info(f'min front distance: {min_dist}')
        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = 'base_link'
        if front_ranges and min(front_ranges) < self.obstacle_distance:
            cmd.twist.linear.x = 0.0
            cmd.twist.angular.z = self.angular_speed
        else:
            cmd.twist.linear.x = self.linear_speed
            cmd.twist.angular.z = 0.0
        self.publisher.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleAvoider()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
