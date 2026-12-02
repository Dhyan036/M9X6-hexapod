import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from os.path import join
import xacro


def generate_launch_description():

    # ── Package directories ───────────────────────────────────────────────
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    pkg_description = get_package_share_directory('M9X6_description')
    pkg_control     = get_package_share_directory('M9X6_control')

    # ── Parse URDF from xacro ─────────────────────────────────────────────
    # Expands M9X6.xacro + M9X6.gazebo + materials.xacro into one URDF string
    robot_description_file = os.path.join(pkg_description, 'urdf', 'M9X6.xacro')
    robot_description_config = xacro.process_file(robot_description_file)
    robot_description = {'robot_description': robot_description_config.toxml()}

    # ── Bridge config path ────────────────────────────────────────────────
    # 18 ROS Float64 → Gz Double bridges (one per joint cmd_pos)
    ros_gz_bridge_config = os.path.join(
        pkg_description, 'config', 'ros_gz_bridge_gazebo.yaml'
    )

    gz_args_arg = DeclareLaunchArgument(
        'gz_args',
        default_value='-r -v 1 empty.sdf',
        description='Arguments to pass to Gazebo Sim'
    )

    # ── 1. Gazebo Sim ─────────────────────────────────────────────────────
    # -r  : run simulation immediately on launch
    # -v 1: concise logging
    # empty.sdf: flat ground plane world
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': LaunchConfiguration('gz_args')}.items(),
    )

    # ── 2. Robot State Publisher ──────────────────────────────────────────
    # Reads /joint_states + robot_description → broadcasts full TF tree
    # Must start before IK node so TF is ready when joint_states arrive
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='both',
        parameters=[robot_description],
    )

    # ── 3. Spawn robot into Gazebo ────────────────────────────────────────
        # -z 0.08 : starts the neutral foot contacts just above the ground.
        #           A higher value makes the robot visibly drop before control
        #           commands arrive.
    # -topic  : reads URDF from /robot_description (published by RSP)
    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_M9X6',
        arguments=[
            '-topic', '/robot_description',
            '-name',  'M9X6',
            '-allow_renaming', 'true',
            '-z', '0.088',
            '-x', '0.0',
            '-y', '0.0',
            '-Y', '0.0',
        ],
        output='screen',
    )

    # ── 4. ROS-GZ Bridge ─────────────────────────────────────────────────
    # Bridges 18 topics: /M9X6/<joint>/cmd_pos
    # Direction: ROS Float64 → Gz Double → JointPositionController plugin
    ros_gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        parameters=[{'config_file': ros_gz_bridge_config}],
        output='screen',
    )

    # ── 5. Hexapod IK Node ────────────────────────────────────────────────
    # Pure IK calculator: /hexapod/leg_targets → /joint_states
    hexapod_ik = Node(
        package='M9X6_control',
        executable='hexapod_ik_node',
        name='hexapod_ik_node',
        output='screen',
        parameters=[{'use_sim_time': True, 'publish_rate': 50.0}],
    )

    # ── 6. Joint Command Relay ────────────────────────────────────────────
    # Reads /joint_states → /M9X6/<joint>/cmd_pos × 18
    joint_relay = TimerAction(
        period=1.0,
        actions=[
            Node(
                package='M9X6_control',
                executable='joint_cmd_relay',
                name='joint_cmd_relay',
                output='screen',
                parameters=[{'use_sim_time': True}],
            )
        ],
    )

    # ── 7. Gait Controller ────────────────────────────────────────────────
    # FSM brain: /cmd_vel → foot trajectories → /hexapod/leg_targets
    gait_controller = TimerAction(
        period=4.0,
        actions=[
            Node(
                package='M9X6_control',
                executable='gait_controller_node',
                name='gait_controller_node',
                output='screen',
                parameters=[{
                    'use_sim_time'  : True,
                    'publish_rate'  : 50.0,
                    # Speed: top speed = 4 * gait_freq * stride_length
                    # = 0.15 m/s. Nav2 commands 0.09, teleop can ask for more.
                    # Higher freq with a shorter stride than before keeps the
                    # step compact (less foot slip) while walking ~3x faster.
                    'gait_freq'     : 0.55,
                    'stride_length' : 0.070,
                    'step_height'   : 0.045,
                    'body_clearance': 0.10,
                    'stance_width'  : 0.7,
                    'body_comp_gain': 0.0,
                    'max_vx'        : 0.14,
                    'max_vy'        : 0.08,
                    'max_wz'        : 1.10,
                }],
            )
        ],
    )

    # ── Launch order ──────────────────────────────────────────────────────
    # t=0s   : Gazebo, RSP, spawn, bridge, IK node — robot at z=0.25
    # t=0.94s: Gz topics appear ("Entity creation successful")
    # t=1.0s : joint_cmd_relay — gentle PID (p=5,d=2,vel=3) drives to neutral stance
    # t=4.0s : gait_controller — starts in STAND (no motion until cmd_vel)
    # t=5s+  : send /cmd_vel to start walking
    return LaunchDescription([
        gz_args_arg,
        gazebo,
        robot_state_publisher,
        spawn,
        ros_gz_bridge,
        hexapod_ik,
        joint_relay,
        gait_controller,
    ])
