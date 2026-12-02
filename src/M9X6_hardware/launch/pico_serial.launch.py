#!/usr/bin/env python3
"""Laptop-only Pico serial control launch.

Starts the URDF publisher and Pico bridge, but not the Pi-only gait, IK,
lidar, or SLAM nodes. Raw firmware commands can be sent on /pico/raw_cmd.
"""

import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import TimerAction
from launch_ros.actions import Node


def generate_launch_description():
    description = get_package_share_directory('M9X6_description')
    xacro_file = os.path.join(description, 'urdf', 'M9X6.xacro')
    robot_description = {
        'robot_description': xacro.process_file(xacro_file).toxml()
    }

    gait_controller = TimerAction(
        period=3.0,
        actions=[Node(
            package='M9X6_control',
            executable='gait_controller_node',
            name='gait_controller_node',
            output='screen',
            parameters=[{
                'publish_rate': 50.0,
                'gait_freq': 0.4167,
                'servo_walk': True,
                'coxa_swing': 15.0,
                'coxa_sign': 1.0,
                'femur_lift': 14.0,
                'femur_lift_sign': 1.0,
                'v3_stance_ratio': 0.65,
                'v3_tibia_lift': 14.0,
                'leg_amp': [0.5, 1.0, 1.0, 1.0, 1.0, 1.0],
            }],
        )]
    )

    return LaunchDescription([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[robot_description],
        ),
        Node(
            package='M9X6_hardware',
            executable='pico_serial_bridge',
            name='pico_serial_bridge',
            output='screen',
            parameters=[{
                'port': '/dev/ttyACM0',
                'baudrate': 115200,
                'auto_reconnect': True,
            }],
        ),
        gait_controller,
    ])
