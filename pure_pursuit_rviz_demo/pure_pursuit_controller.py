import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, Point
from nav_msgs.msg import Odometry, Path
from visualization_msgs.msg import Marker
import math
import numpy as np


class PurePursuitController(Node):
    def __init__(self):
        super().__init__('pure_pursuit_controller')
        self.declare_parameter('lookahead_distance', 1.0)
        self.declare_parameter('target_speed', 0.5)
        self.lookahead_distance = self.get_parameter('lookahead_distance').value
        self.target_speed = self.get_parameter('target_speed').value

        self.path_points = []
        self.current_pose = None
        self.path_received = False

        self.path_sub = self.create_subscription(Path, '/reference_path', self.path_callback, 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.marker_pub = self.create_publisher(Marker, '/lookahead_point', 10)

        self.timer = self.create_timer(0.05, self.control_loop)  # 20 Hz

        self.get_logger().info('Pure Pursuit controller started')
        self.get_logger().info(f'Lookahead distance: {self.lookahead_distance}')
        self.get_logger().info(f'Target speed: {self.target_speed}')

    def path_callback(self, msg):
        self.path_points = []
        for pose in msg.poses:
            x = pose.pose.position.x
            y = pose.pose.position.y
            self.path_points.append((x, y))
        self.path_received = True
        self.get_logger().info(f'Received path with {len(self.path_points)} points')

    def odom_callback(self, msg):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        # Convert quaternion to yaw
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        self.current_pose = (x, y, yaw)

    def control_loop(self):
        if not self.path_received or self.current_pose is None:
            return

        # Find nearest point on path
        robot_x, robot_y, robot_yaw = self.current_pose
        min_dist = float('inf')
        nearest_idx = 0
        for i, (px, py) in enumerate(self.path_points):
            dist = math.hypot(px - robot_x, py - robot_y)
            if dist < min_dist:
                min_dist = dist
                nearest_idx = i

        # Find lookahead point
        lookahead_point = None
        for i in range(nearest_idx, len(self.path_points)):
            px, py = self.path_points[i]
            dist = math.hypot(px - robot_x, py - robot_y)
            if dist >= self.lookahead_distance:
                lookahead_point = (px, py)
                lookahead_idx = i
                break

        # If not found, use the last point
        if lookahead_point is None:
            lookahead_point = self.path_points[-1]
            lookahead_idx = len(self.path_points) - 1

        # Compute control
        lx, ly = lookahead_point
        dx = lx - robot_x
        dy = ly - robot_y
        target_distance = math.hypot(dx, dy)
        # Angle from robot to lookahead point in world frame
        angle_to_target = math.atan2(dy, dx)
        # Alpha is the angle between robot heading and direction to lookahead point
        alpha = angle_to_target - robot_yaw
        # Normalize alpha to [-pi, pi]
        alpha = math.atan2(math.sin(alpha), math.cos(alpha))

        # Pure Pursuit formula
        curvature = 2.0 * math.sin(alpha) / target_distance
        omega = self.target_speed * curvature

        # Publish cmd_vel
        cmd = Twist()
        cmd.linear.x = self.target_speed
        cmd.angular.z = omega
        self.cmd_vel_pub.publish(cmd)

        # Publish lookahead point marker
        marker = Marker()
        marker.header.frame_id = 'odom'
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'lookahead'
        marker.id = 0
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.position.x = lx
        marker.pose.position.y = ly
        marker.pose.position.z = 0.0
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.2
        marker.scale.y = 0.2
        marker.scale.z = 0.2
        marker.color.r = 0.0
        marker.color.g = 1.0
        marker.color.b = 0.0
        marker.color.a = 1.0
        self.marker_pub.publish(marker)

        self.get_logger().debug(
            f'Robot: ({robot_x:.2f}, {robot_y:.2f}, {robot_yaw:.2f}), '
            f'Lookahead: ({lx:.2f}, {ly:.2f}), '
            f'Alpha: {math.degrees(alpha):.1f}°, '
            f'Curvature: {curvature:.3f}, '
            f'Omega: {omega:.3f}'
        )


def main(args=None):
    rclpy.init(args=args)
    node = PurePursuitController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
