#!/usr/bin/env python3
"""
twin.launch.py
--------------
Digital twin view of the REAL M9X6 robot — run this on the LAPTOP
while the robot runs `ros2 launch M9X6_hardware real.launch.py` on the Pi.

Why RViz-only (no robot_state_publisher here):
  The Pi's real.launch.py already runs robot_state_publisher, which
  broadcasts the TF tree of the live robot over the ROS network. If this
  launch started a second RSP, the two would fight over /tf (last-write
  wins → jittery model). So this launch ONLY runs RViz: the RobotModel
  display loads the URDF from the `robot_description` parameter (local
  copy), and all frame poses come from the Pi's /tf.

Requirements:
  - Laptop and Pi on the same network, SAME ROS_DOMAIN_ID:
        export ROS_DOMAIN_ID=0        # same value on both machines
  - Verify discovery from the laptop before launching:
        ros2 topic list               # should show /joint_states, /tf, /cmd_vel

Usage:
  laptop$ source install/setup.bash
  laptop$ ros2 launch M9X6_description twin.launch.py

Tip: subscribe the RobotModel display's topic to the bridge's echo:
  RViz already shows /joint_states by default — the bridge publishes the
  real servo-commanded angles (servo° − 90, in radians).
"""

import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import xacro


def generate_launch_description():

    share_dir = get_package_share_directory('M9X6_description')

    # ── Parse URDF from xacro (local model copy for the RobotModel display) ─
    xacro_file = os.path.join(share_dir, 'urdf', 'M9X6.xacro')
    robot_urdf = xacro.process_file(xacro_file).toxml()

    # ── RViz config ─────────────────────────────────────────────────────────
    # Fixed Frame: base_link — matches the root frame the Pi's RSP publishes
    rviz_config_file = os.path.join(share_dir, 'config', 'display.rviz')

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_file],
        parameters=[
            {'robot_description': robot_urdf},
        ],
        output='screen',
    )

    return LaunchDescription([
        rviz_node,
    ])
