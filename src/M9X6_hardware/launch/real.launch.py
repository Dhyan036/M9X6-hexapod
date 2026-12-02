#!/usr/bin/env python3
"""
real.launch.py
--------------
Launches the M9X6 hexapod hardware pipeline on the Pi4.

Run via SSH:
  ssh pi4@192.168.x.x
  cd ~/dev_ws && source install/setup.bash
  ros2 launch M9X6_hardware real.launch.py

Pipeline:
  /cmd_vel → gait_controller → /hexapod/leg_targets
           → hexapod_ik_node → /joint_states + /joint_commands
                              → pico_serial_bridge → USB UART → Pico → 18 servos
"""

import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from os.path import join
from ament_index_python.packages import get_package_share_directory
import xacro


def generate_launch_description():

    pkg_description = get_package_share_directory('M9X6_description')
    pkg_control     = get_package_share_directory('M9X6_control')
    pkg_hardware    = get_package_share_directory('M9X6_hardware')

    # ── Parse URDF from xacro ─────────────────────────────────────────────
    robot_description_file = os.path.join(pkg_description, 'urdf', 'M9X6.xacro')
    robot_description_config = xacro.process_file(robot_description_file)
    robot_description = {'robot_description': robot_description_config.toxml()}

    # ── Robot State Publisher ──────────────────────────────────────────────
    # Reads /joint_states + robot_description → broadcasts TF tree
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[robot_description],
    )

    # ── Hexapod IK Node ────────────────────────────────────────────────────
    # /hexapod/leg_targets → /joint_states + /joint_commands
    # NOTE: its /joint_states is remapped to /joint_states_ik — the Pico
    # bridge is the ONLY writer of /joint_states on the real stack (it
    # publishes the servo-commanded echo). Two publishers on the same
    # topic would make robot_state_publisher / the digital twin flicker
    # between sim-solved and real angles.
    hexapod_ik = Node(
        package='M9X6_control',
        executable='hexapod_ik_node',
        name='hexapod_ik_node',
        output='screen',
        parameters=[{'publish_rate': 50.0}],
        remappings=[
            ('/joint_states', '/joint_states_ik'),
        ],
    )

    # ── Gait Controller ────────────────────────────────────────────────────
    # FSM brain: /cmd_vel → foot trajectories → /hexapod/leg_targets
    # Delayed 3s to let hardware settle after power-on
    gait_controller = TimerAction(
        period=3.0,
        actions=[
            Node(
                package='M9X6_control',
                executable='gait_controller_node',
                name='gait_controller_node',
                output='screen',
                parameters=[{
                    'publish_rate'  : 50.0,
                    'gait_freq'     : 0.4167, # v3 default: 2.4 seconds/cycle
                    'stride_length' : 0.030,
                    'step_height'   : 0.020,
                    'body_clearance': 0.10,
                    'stance_width'  : 0.7,
                    'body_comp_gain': 0.0,
                    'max_vx'        : 0.1,
                    'max_vy'        : 0.03,
                    'max_wz'        : 0.80,
                    # Leg 1 reduced to 50%: its PCA1 channels are
                    # cross-coupled (damaged driver), full stride makes
                    # the other two leg-1 motors twitch along.
                    'leg_amp'       : [0.5, 1.0, 1.0, 1.0, 1.0, 1.0],
                    # Servo-space gait (no IK): coxa sweeps ±25° around
                    # 90 (65↔115), tripod anti-phased. Flip coxa_sign to
                    # -1 if the robot walks backward.
                    'servo_walk'    : True,
                    'coxa_swing'    : 15.0,  # v3 stride-deg
                    'coxa_sign'     : 1.0,
                    # Femur lift = step HEIGHT: lifts the foot during the
                    # return stroke so it doesn't drag (15° ≈ ~21mm of
                    # foot lift with an 80mm femur; still inside femur
                    # servo limits 55-145). Flip femur_lift_sign to -1 if
                    # the feet DIG into the ground instead of lifting.
                    'femur_lift'       : 14.0,
                    'femur_lift_sign'  : 1.0,
                    'v3_stance_ratio'  : 0.65,
                    'v3_tibia_lift'    : 14.0,
                }],
            )
        ],
    )

    # ── Pico Serial Bridge ─────────────────────────────────────────────────
    # Reads /joint_commands → USB UART → Pico → PCA9685 → 18 servos
    # Also reads ADC feedback → /joint_states
    pico_bridge = Node(
        package='M9X6_hardware',
        executable='pico_serial_bridge',
        name='pico_serial_bridge',
        output='screen',
        parameters=[{
            'port':           '/dev/ttyACM0',
            'baudrate':       115200,
            'auto_reconnect': True,
            # Fewer ADC 'F' scans: each blocks the Pico firmware ~45ms,
            # stalling servo writes mid-sweep → jerky walk.
            'adc_feedback_hz': 0.5,
            # Commanded-step deadband: don't re-send a servo position until
            # it moved >= 2° — stops the CW/CCW hunting under load.
            'servo_deadband' : 2.0,
        }],
    )

    # ── Launch order ──────────────────────────────────────────────────────
    # t=0s : RSP, IK node, serial bridge start
    # t=3s : gait controller starts in STAND (no motion until cmd_vel)
    # t=4s+ : send /cmd_vel to start walking
    return LaunchDescription([
        robot_state_publisher,
        hexapod_ik,
        pico_bridge,
        gait_controller,
    ])
