# Pure Pursuit Virtual Car Path Tracking Demo

This ROS2 package demonstrates Pure Pursuit path tracking using a virtual car in RViz2.

## Package Structure

```
pure_pursuit_rviz_demo/
├── package.xml
├── setup.py
├── launch/
│   └── demo.launch.py
├── urdf/
│   └── simple_car.urdf
├── rviz/
│   └── pure_pursuit_demo.rviz
├── pure_pursuit_rviz_demo/
│   ├── path_publisher.py
│   ├── pure_pursuit_controller.py
│   ├── virtual_robot.py
│   └── common.py
└── README.md
```

## How to Build

```bash
# Source ROS2 (Jazzy)
source /opt/ros/jazzy/setup.bash

# Navigate to the package directory
cd /home/infinity/pure_pursuit_rviz_demo

# Build the package
colcon build --packages-select pure_pursuit_rviz_demo
```

## How to Run

```bash
# Source the workspace
source install/setup.bash

# Launch the demo (default parameters)
ros2 launch pure_pursuit_rviz_demo demo.launch.py

# With custom parameters
ros2 launch pure_pursuit_rviz_demo demo.launch.py \
  lookahead_distance:=0.8 \
  target_speed:=1.0 \
  path_type:=corner
```

## Launch Arguments

- `lookahead_distance` (default: 1.0): Lookahead distance for Pure Pursuit controller (meters).
- `target_speed` (default: 0.5): Target linear speed (m/s).
- `path_type` (default: s_curve): Type of reference path (`straight`, `s_curve`, `corner`).
- `use_rviz` (default: true): Whether to launch RViz2.

## Experiment Components Explanation

### `/reference_path` (nav_msgs/msg/Path)
- **Purpose**: Represents the desired trajectory for the robot to follow.
- **Publisher**: `path_publisher` node.
- **Content**: A sequence of poses (position and orientation) defining the reference path.
- **Usage**: The Pure Pursuit controller uses this path to compute velocity commands.

### `/cmd_vel` (geometry_msgs/msg/Twist)
- **Purpose**: Velocity command sent to the robot's chassis.
- **Publisher**: `pure_pursuit_controller` node.
- **Consumer**: `virtual_robot` node (simulates the robot's motion).
- **Content**: Linear velocity (x) and angular velocity (z) in the robot's frame.
- **Role**: This is the output of the control loop, instructing the robot how to move.

### `/odom` (nav_msgs/msg/Odometry)
- **Purpose**: Provides the robot's estimated position and velocity in the `odom` frame.
- **Publisher**: `virtual_robot` node.
- **Content**: Position (x, y, z) and orientation (quaternion), plus linear and angular velocities.
- **Usage**: The Pure Pursuit controller subscribes to this to know the robot's current pose for control calculations.
- **Note**: In real robots, this is typically published by the robot's odometry system (wheel encoders, IMU, etc.).

### TF (Transform)
- **Purpose**: Provides coordinate frame transformations between different parts of the robot and the world.
- **Key Transform**: `odom -> base_link`
  - **Publisher**: `virtual_robot` node.
  - **Meaning**: Represents the robot's pose (position and orientation) in the `odom` frame.
  - **Importance**: This transform allows RViz2 to display the robot model at the correct location.
- **Other Transforms**: Published by `robot_state_publisher` based on URDF (fixed joints between links).

### URDF (Unified Robot Description Format)
- **Purpose**: Describes the robot's physical structure, visual appearance, and kinematic chain.
- **Content**: Links (visual geometry, colors) and joints (connections, fixed or moving).
- **Usage**: Loaded by `robot_state_publisher` to publish static transforms (e.g., `base_link -> body_link`) and provide the robot model for RViz2 visualization.
- **Role**: Defines "what the robot looks like", not "where it is" (that's handled by TF).

### RViz2 (ROS Visualization)
- **Purpose**: A 3D visualization tool for ROS2.
- **Function**: Displays the robot model, paths, markers, and other data in a 3D environment.
- **Subscriptions**:
  - `/reference_path` (Path display)
  - `/actual_path` (Path display)
  - `/lookahead_point` (Marker display)
  - TF (to position the robot model)
  - `/robot_description` (to load the robot model)
- **Role**: Provides real-time visualization of the robot's motion, the reference path, and the Pure Pursuit tracking behavior.

## Pure Pursuit Algorithm Summary

1. **Find nearest point**: Locate the closest point on the reference path to the robot's current position.
2. **Find lookahead point**: Starting from the nearest point, move forward along the path until the distance to the robot equals `lookahead_distance`.
3. **Compute curvature**: Calculate the curvature needed to reach the lookahead point using the formula:
   \[
   \text{curvature} = \frac{2 \sin(\alpha)}{d}
   \]
   where \(\alpha\) is the angle between the robot's heading and the direction to the lookahead point, and \(d\) is the distance to the lookahead point.
4. **Compute angular velocity**: \(\omega = v \times \text{curvature}\).
5. **Publish velocity**: Send the linear velocity (constant `target_speed`) and computed angular velocity as a Twist message.

## Troubleshooting

- **No robot model visible**: Ensure `robot_state_publisher` is running and the URDF is correct.
- **Path not visible**: Check that `path_publisher` is publishing on `/reference_path`.
- **Robot not moving**: Verify that `virtual_robot` is subscribing to `/cmd_vel` and publishing `/odom`.
- **Controller not working**: Ensure both `/reference_path` and `/odom` are being published.

## License

Apache-2.0
