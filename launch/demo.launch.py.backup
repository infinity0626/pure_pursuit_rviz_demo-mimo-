import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    # Package directory
    pkg_dir = get_package_share_directory('pure_pursuit_rviz_demo')

    # Launch arguments
    lookahead_distance_arg = DeclareLaunchArgument(
        'lookahead_distance',
        default_value='1.0',
        description='Lookahead distance for Pure Pursuit controller'
    )
    target_speed_arg = DeclareLaunchArgument(
        'target_speed',
        default_value='0.5',
        description='Target linear speed (m/s)'
    )
    path_type_arg = DeclareLaunchArgument(
        'path_type',
        default_value='s_curve',
        description='Type of reference path: straight, s_curve, corner'
    )
    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz',
        default_value='true',
        description='Whether to launch RViz2'
    )

    # Launch configurations
    lookahead_distance = LaunchConfiguration('lookahead_distance')
    target_speed = LaunchConfiguration('target_speed')
    path_type = LaunchConfiguration('path_type')
    use_rviz = LaunchConfiguration('use_rviz')

    # Robot description (URDF)
    urdf_file = os.path.join(pkg_dir, 'urdf', 'simple_car.urdf')
    robot_description = ParameterValue(Command(['cat ', urdf_file]), value_type=str)

    # Nodes
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description}]
    )

    path_publisher_node = Node(
        package='pure_pursuit_rviz_demo',
        executable='path_publisher',
        name='path_publisher',
        output='screen',
        parameters=[{'path_type': path_type}]
    )

    virtual_robot_node = Node(
        package='pure_pursuit_rviz_demo',
        executable='virtual_robot',
        name='virtual_robot',
        output='screen',
        parameters=[{'initial_x': 0.0, 'initial_y': 0.0, 'initial_yaw': 0.0}]
    )

    pure_pursuit_controller_node = Node(
        package='pure_pursuit_rviz_demo',
        executable='pure_pursuit_controller',
        name='pure_pursuit_controller',
        output='screen',
        parameters=[{
            'lookahead_distance': lookahead_distance,
            'target_speed': target_speed,
        }]
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', os.path.join(pkg_dir, 'rviz', 'pure_pursuit_demo.rviz')],
        condition=IfCondition(use_rviz)
    )

    return LaunchDescription([
        lookahead_distance_arg,
        target_speed_arg,
        path_type_arg,
        use_rviz_arg,
        robot_state_publisher_node,
        path_publisher_node,
        virtual_robot_node,
        pure_pursuit_controller_node,
        rviz_node,
    ])
