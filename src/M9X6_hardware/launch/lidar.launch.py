#!/usr/bin/env python3
"""
lidar.launch.py
---------------
Starts the RPLIDAR A1/A2 driver (sllidar_ros2) on the Pi and publishes
`/scan` [sensor_msgs/LaserScan] in the `lidar_1` frame.

The frame_id matches the URDF's `lidar_joint` (fixed, 2.6cm above
base_link), which the Pi's robot_state_publisher already broadcasts — so
the laser scan lands exactly on top of the robot in the digital twin.

Prereqs (one time, on the Pi):
  cd ~/dev_ws/src
  git clone https://github.com/Slamtec/sllidar_ros2.git
  cd ~/dev_ws && colcon build --symlink-install --packages-select sllidar_ros2
  # serial permission (dialout group usually enough; else:)
  sudo chmod 777 /dev/ttyUSB0     # or: cd src/sllidar_ros2 && bash scripts/create_udev_rules.sh

Usage (on the Pi, lidar USB plugged in):
  ros2 launch M9X6_hardware lidar.launch.py

Optional overrides:
  ros2 launch M9X6_hardware lidar.launch.py serial_port:=/dev/ttyUSB0 frame_id:=lidar_1

NOTE: defaults are for the RPLIDAR A1 (115200 baud). If you actually have
an A2M8, override the baud:  serial_baudrate:=256000
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    # ── Launch arguments (defaults match sllidar_ros2's A1 launch) ─────────
    channel_type    = LaunchConfiguration('channel_type',    default='serial')
    serial_port     = LaunchConfiguration('serial_port',     default='/dev/ttyUSB0')
    serial_baudrate = LaunchConfiguration('serial_baudrate', default='115200')
    frame_id        = LaunchConfiguration('frame_id',        default='lidar_1')
    inverted        = LaunchConfiguration('inverted',        default='false')
    angle_compensate = LaunchConfiguration('angle_compensate', default='true')
    scan_mode       = LaunchConfiguration('scan_mode',       default='Sensitivity')

    lidar_node = Node(
        package='sllidar_ros2',
        executable='sllidar_node',
        name='sllidar_node',
        output='screen',
        parameters=[{
            'channel_type':     channel_type,
            'serial_port':      serial_port,
            'serial_baudrate':  serial_baudrate,
            'frame_id':         frame_id,
            'inverted':         inverted,
            'angle_compensate': angle_compensate,
            'scan_mode':        scan_mode,
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument('channel_type',    default_value=channel_type),
        DeclareLaunchArgument('serial_port',     default_value=serial_port),
        DeclareLaunchArgument('serial_baudrate', default_value=serial_baudrate),
        DeclareLaunchArgument('frame_id',        default_value=frame_id),
        DeclareLaunchArgument('inverted',        default_value=inverted),
        DeclareLaunchArgument('angle_compensate', default_value=angle_compensate),
        DeclareLaunchArgument('scan_mode',       default_value=scan_mode),
        lidar_node,
    ])
