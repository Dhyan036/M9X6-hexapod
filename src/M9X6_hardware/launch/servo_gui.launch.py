#!/usr/bin/env python3
"""
servo_gui.launch.py
-------------------
Manual servo control mode: robot_state_publisher + pico_serial_bridge + the
web servo GUI. No IK, no gait — you drive each joint directly.

This is the motor-test mode. Only the Pico is required: run it on the Pi4
or straight on a laptop with the Pico on USB. (Ctrl+C real.launch.py first
if it is already running — two bridges cannot share the serial port.)

    cd ~/dev_ws && source install/setup.bash
    ros2 launch M9X6_hardware servo_gui.launch.py

Then open in any browser:
    http://localhost:8080        (on the machine that launched it)
    http://<machine-ip>:8080     (from anywhere on the network)

The bridge auto-detects the Pico on /dev/ttyACM* or /dev/ttyUSB*, so the
`port` parameter below is a preference, not a requirement.
"""

import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import xacro


def generate_launch_description():

    pkg_description = get_package_share_directory('M9X6_description')
    pkg_hardware    = get_package_share_directory('M9X6_hardware')

    # ── Parse URDF from xacro (for TF in RViz) ────────────────────────────
    robot_description_file = os.path.join(pkg_description, 'urdf', 'M9X6.xacro')
    robot_description_config = xacro.process_file(robot_description_file)
    robot_description = {'robot_description': robot_description_config.toxml()}

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[robot_description],
    )

    # ── Pico Serial Bridge ─────────────────────────────────────────────────
    pico_bridge = Node(
        package='M9X6_hardware',
        executable='pico_serial_bridge',
        name='pico_serial_bridge',
        output='screen',
        parameters=[{
            'port':           '/dev/ttyACM0',   # preference — auto-detected if absent
            'baudrate':       115200,
            'auto_reconnect': True,
        }],
    )

    # ── Web Servo GUI ─────────────────────────────────────────────────────
    servo_gui = Node(
        package='M9X6_hardware',
        executable='servo_gui',
        name='servo_gui',
        output='screen',
    )

    return LaunchDescription([
        robot_state_publisher,
        pico_bridge,
        servo_gui,
    ])
