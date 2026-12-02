#!/usr/bin/env python3
r"""Gazebo + lidar + SLAM + Nav2 + RViz for the M9X6 hexapod.

navigation.launch.py
--------------------

Click **2D Goal Pose** in RViz and the hexapod walks there.

Pipeline (each arrow is a verified topic / TF edge):

  gpu_lidar (lidar_1)      -> /scan  ------------------+
  OdometryPublisher        -> /odom, odom->base_link   |
  slam_toolbox             -> /map, map->odom          |
                                                       v
                                          NavFn global planner
                                                       |
                                          RPP path follower
                                                       |
                          /cmd_vel_nav -> velocity_smoother -> /cmd_vel
                                                       |
                                          gait_controller_node (FSM)
                                                       |
                                          /hexapod/leg_targets -> IK -> joints

`mapping.launch.py` supplies everything up to and including SLAM; this file
adds the Nav2 servers on top of the live SLAM map, so the map keeps growing
while you navigate (no saved map or AMCL needed).

Why the velocity smoother is in the chain: controller_server and
behavior_server publish /cmd_vel_nav; nav2_velocity_smoother ramps that and
publishes cmd_vel_smoothed, which this launch remaps to /cmd_vel because that
is the topic gait_controller_node subscribes to. Teleop with
`ros2 topic pub /cmd_vel ...` still works while Nav2 is idle, and the gait
FSM's 5 s command watchdog stops the robot if Nav2 dies mid-walk.

Usage:
  # 1. bring up sim + SLAM + Nav2 + RViz
  ros2 launch M9X6_description navigation.launch.py

  # 2. click "2D Goal Pose" in RViz, then drag the arrow to set heading.

  # Headless (no RViz), e.g. for a scripted goal:
  ros2 launch M9X6_description navigation.launch.py rviz:=false

  # Send a goal from the CLI instead of clicking:
  ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \\
      "{pose: {header: {frame_id: map}, pose: {position: {x: 1.2, y: 0.0}, \\
      orientation: {w: 1.0}}}}"

Arguments:
  params_file:=<yaml>     default: share/M9X6_description/config/nav2_hexapod_params.yaml
  world:=<path to .sdf>   default: share/M9X6_description/worlds/mapping_room.sdf
  rviz:=false             run headless
  rviz_config:=<path>     default: share/M9X6_description/config/navigation.rviz
  nav_delay:=6.0          seconds to wait before starting Nav2 so SLAM has a first map
  use_sim_time:=true      pass false only for a real robot
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter


def generate_launch_description():
    """Build the launch description for the navigation stack."""
    pkg_description = get_package_share_directory('M9X6_description')

    params_file = LaunchConfiguration('params_file')
    world = LaunchConfiguration('world')
    use_sim_time = LaunchConfiguration('use_sim_time')
    rviz_enabled = LaunchConfiguration('rviz')
    rviz_config = LaunchConfiguration('rviz_config')
    nav_delay = LaunchConfiguration('nav_delay')

    declare_params_file = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(
            pkg_description, 'config', 'nav2_hexapod_params.yaml'),
        description='Nav2 parameters for the hexapod',
    )

    declare_world = DeclareLaunchArgument(
        'world',
        default_value=os.path.join(
            pkg_description, 'worlds', 'mapping_room.sdf'),
        description='Gazebo world (must load gz-sim-sensors-system)',
    )

    declare_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use Gazebo /clock',
    )

    declare_rviz = DeclareLaunchArgument(
        'rviz',
        default_value='true',
        description='Start RViz with the navigation layout',
    )

    declare_rviz_config = DeclareLaunchArgument(
        'rviz_config',
        default_value=os.path.join(
            pkg_description, 'config', 'navigation.rviz'),
        description='RViz layout (needs the 2D Goal Pose tool)',
    )

    declare_nav_delay = DeclareLaunchArgument(
        'nav_delay',
        default_value='6.0',
        description='Seconds to wait before starting Nav2 (lets SLAM publish a map)',
    )

    # ── Sim + SLAM + RViz ─────────────────────────────────────────────────
    # rviz_config is overridden so the window that opens has the goal tool,
    # the global/local costmaps and the plan display already enabled.
    sim_and_slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_description, 'launch', 'mapping.launch.py')
        ),
        launch_arguments={
            'world': world,
            'use_sim_time': use_sim_time,
            'rviz': rviz_enabled,
            'rviz_config': rviz_config,
        }.items(),
    )

    # ── Nav2 servers ──────────────────────────────────────────────────────
    # /tf and /tf_static are remapped to the relative names every Nav2 node
    # expects (they would otherwise publish under a doubled '/tf' when a
    # namespace is used).
    tf_remaps = [('/tf', 'tf'), ('/tf_static', 'tf_static')]

    lifecycle_nodes = [
        'controller_server',
        'planner_server',
        'behavior_server',
        'bt_navigator',
        'velocity_smoother',
    ]

    nav2_nodes = GroupAction(
        actions=[
            # One place to force sim time on all five servers at once.
            SetParameter('use_sim_time', use_sim_time),

            Node(
                package='nav2_controller',
                executable='controller_server',
                name='controller_server',
                output='screen',
                parameters=[params_file],
                remappings=tf_remaps + [('cmd_vel', 'cmd_vel_nav')],
            ),
            Node(
                package='nav2_planner',
                executable='planner_server',
                name='planner_server',
                output='screen',
                parameters=[params_file],
                remappings=tf_remaps,
            ),
            Node(
                package='nav2_behaviors',
                executable='behavior_server',
                name='behavior_server',
                output='screen',
                parameters=[params_file],
                remappings=tf_remaps + [('cmd_vel', 'cmd_vel_nav')],
            ),
            Node(
                package='nav2_bt_navigator',
                executable='bt_navigator',
                name='bt_navigator',
                output='screen',
                parameters=[params_file],
                remappings=tf_remaps,
            ),
            Node(
                package='nav2_velocity_smoother',
                executable='velocity_smoother',
                name='velocity_smoother',
                output='screen',
                parameters=[params_file],
                # in: controller output, out: the gait controller's topic
                remappings=tf_remaps + [
                    ('cmd_vel', 'cmd_vel_nav'),
                    ('cmd_vel_smoothed', 'cmd_vel'),
                ],
            ),
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_navigation',
                output='screen',
                parameters=[
                    {'autostart': True},
                    {'node_names': lifecycle_nodes},
                ],
            ),
        ]
    )

    # Nav2 is started slightly after SLAM: its global costmap builds its
    # static layer from /map, and activating it against a map that does not
    # exist yet only produces a spray of "no map received" warnings.
    start_nav2 = TimerAction(period=nav_delay, actions=[nav2_nodes])

    return LaunchDescription([
        declare_params_file,
        declare_world,
        declare_sim_time,
        declare_rviz,
        declare_rviz_config,
        declare_nav_delay,
        sim_and_slam,
        start_nav2,
    ])
