#!/usr/bin/env python3
"""
control.launch.py
------------------
Launches the M9X6 hexapod control pipeline:

  gait_controller_node --> /hexapod/leg_targets --> hexapod_ik_node --> /joint_states --> joint_cmd_relay --> /M9X6/<joint>/cmd_pos

Run alongside gazebo.launch.py for simulation, or standalone with display.launch.py for RViz-only.
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration


def generate_launch_description():

    gait_freq = LaunchConfiguration('gait_freq', default='0.5')
    stride    = LaunchConfiguration('stride_length', default='0.030')
    step_h    = LaunchConfiguration('step_height', default='0.015')
    clearance = LaunchConfiguration('body_clearance', default='0.04')
    stance_w  = LaunchConfiguration('stance_width', default='1.0')
    max_vx    = LaunchConfiguration('max_vx', default='0.10')
    max_vy    = LaunchConfiguration('max_vy', default='0.06')
    max_wz    = LaunchConfiguration('max_wz', default='0.8')
    pub_rate  = LaunchConfiguration('publish_rate', default='50.0')

    gait_controller = Node(
        package='M9X6_control',
        executable='gait_controller_node',
        name='gait_controller_node',
        output='screen',
        parameters=[{
            'publish_rate':   pub_rate,
            'gait_freq':      gait_freq,
            'stride_length':  stride,
            'step_height':    step_h,
            'body_clearance': clearance,
            'stance_width':   stance_w,
            'max_vx':         max_vx,
            'max_vy':         max_vy,
            'max_wz':         max_wz,
        }],
    )

    hexapod_ik = Node(
        package='M9X6_control',
        executable='hexapod_ik_node',
        name='hexapod_ik_node',
        output='screen',
        parameters=[{
            'publish_rate': pub_rate,
        }],
    )

    joint_relay = Node(
        package='M9X6_control',
        executable='joint_cmd_relay',
        name='joint_cmd_relay',
        output='screen',
    )

    return LaunchDescription([
        gait_controller,
        hexapod_ik,
        joint_relay,
    ])
