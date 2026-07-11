import math
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped


def generate_straight_path(num_points=100, spacing=0.1):
    """Generate a straight path along the x-axis."""
    path = Path()
    path.header.frame_id = 'odom'
    path.header.stamp = None  # will be set later
    for i in range(num_points):
        pose = PoseStamped()
        pose.header.frame_id = 'odom'
        pose.pose.position.x = i * spacing
        pose.pose.position.y = 0.0
        pose.pose.position.z = 0.0
        pose.pose.orientation.w = 1.0
        path.poses.append(pose)
    return path


def generate_s_curve_path(num_points=200, amplitude=2.0, wavelength=4.0):
    """Generate an S-curve path."""
    path = Path()
    path.header.frame_id = 'odom'
    for i in range(num_points):
        x = i * 0.1
        y = amplitude * math.sin(2 * math.pi * x / wavelength)
        pose = PoseStamped()
        pose.header.frame_id = 'odom'
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = 0.0
        # orientation tangent to path
        dx = 1.0
        dy = amplitude * (2 * math.pi / wavelength) * math.cos(2 * math.pi * x / wavelength)
        yaw = math.atan2(dy, dx)
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        path.poses.append(pose)
    return path


def generate_corner_path(num_points=150, turn_radius=2.0):
    """Generate a path with a 90-degree turn."""
    path = Path()
    path.header.frame_id = 'odom'
    # straight segment
    straight_len = 5.0
    for i in range(num_points // 3):
        x = i * (straight_len / (num_points // 3))
        y = 0.0
        pose = PoseStamped()
        pose.header.frame_id = 'odom'
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = 0.0
        pose.pose.orientation.w = 1.0
        path.poses.append(pose)
    # turn segment (quarter circle)
    center_x = straight_len
    center_y = turn_radius
    for i in range(num_points // 3):
        angle = -math.pi / 2 + i * (math.pi / 2) / (num_points // 3)
        x = center_x + turn_radius * math.cos(angle)
        y = center_y + turn_radius * math.sin(angle)
        pose = PoseStamped()
        pose.header.frame_id = 'odom'
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = 0.0
        yaw = angle + math.pi / 2
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        path.poses.append(pose)
    # straight after turn
    for i in range(num_points // 3):
        x = straight_len + i * (straight_len / (num_points // 3))
        y = center_y + turn_radius
        pose = PoseStamped()
        pose.header.frame_id = 'odom'
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = 0.0
        pose.pose.orientation.w = 1.0
        path.poses.append(pose)
    return path
