#!/usr/bin/env python3
"""Minimal lidar + URDF + sequential leg test launch for the Pi."""

import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import TimerAction
from launch_ros.actions import Node


def generate_launch_description():
    description = get_package_share_directory('M9X6_description')
    robot_file = os.path.join(description, 'urdf', 'M9X6.xacro')
    robot_description = {
        'robot_description': xacro.process_file(robot_file).toxml()
    }

    lidar = Node(
        package='sllidar_ros2',
        executable='sllidar_node',
        name='sllidar_node',
        output='screen',
        parameters=[{
            'channel_type': 'serial',
            'serial_port': '/dev/ttyUSB0',
            'serial_baudrate': 115200,
            'frame_id': 'lidar_1',
            'inverted': False,
            'angle_compensate': True,
            'scan_mode': 'Sensitivity',
        }],
    )

    leg_sequence = TimerAction(
        period=3.0,
        actions=[Node(
            package='M9X6_hardware',
            executable='leg_sequence',
            name='leg_sequence',
            output='screen',
            parameters=[{
                'port': '/dev/ttyACM0',
                'hold_seconds': 2.0,
                'gap_seconds': 2.0,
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
            executable='static_joint_states',
            name='static_joint_states',
            output='screen',
        ),
        lidar,
        leg_sequence,
    ])
