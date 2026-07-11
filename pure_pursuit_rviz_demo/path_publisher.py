import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path
from .common import generate_straight_path, generate_s_curve_path, generate_corner_path


class PathPublisher(Node):
    def __init__(self):
        super().__init__('path_publisher')
        self.declare_parameter('path_type', 's_curve')
        self.path_type = self.get_parameter('path_type').value
        self.publisher_ = self.create_publisher(Path, '/reference_path', 10)
        self.timer = self.create_timer(1.0, self.publish_path)
        self.get_logger().info(f'Path publisher started, path type: {self.path_type}')

    def publish_path(self):
        if self.path_type == 'straight':
            path = generate_straight_path()
        elif self.path_type == 's_curve':
            path = generate_s_curve_path()
        elif self.path_type == 'corner':
            path = generate_corner_path()
        else:
            self.get_logger().warn(f'Unknown path type: {self.path_type}, using s_curve')
            path = generate_s_curve_path()
        path.header.stamp = self.get_clock().now().to_msg()
        self.publisher_.publish(path)
        self.get_logger().debug('Published reference path')


def main(args=None):
    rclpy.init(args=args)
    node = PathPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
