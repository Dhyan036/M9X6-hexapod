#!/usr/bin/env python3
"""Gazebo + simulated lidar + online SLAM (slam_toolbox) + RViz.

mapping.launch.py
-----------------

Pipeline:
  gpu_lidar sensor (lidar_1)  ->  /scan           (10 Hz, 720 rays, 0.30-12 m)
  OdometryPublisher plugin    ->  /odom, /tf      (odom -> base_link)
  robot_state_publisher       ->  /tf             (base_link -> lidar_1, legs)
  slam_toolbox                ->  /map, map->odom
  gait_controller             ->  walks on /cmd_vel

3D sim sensors only work if the world loads gz-sim-sensors-system, so this
launch starts Gazebo with worlds/mapping_room.sdf (an 8x8 m room with
obstacles) instead of the empty world. An empty world has the sensors
plugin missing AND nothing to map.

Usage:
  # 1. start sim + SLAM + RViz
  ros2 launch M9X6_description mapping.launch.py

  # 2. drive the robot around (second terminal) so the map builds
  ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.03}}"

  # 3. save the finished map (pose graph: <name>.posegraph + <name>.data)
  ros2 service call /slam_toolbox/serialize_map \
      slam_toolbox/srv/SerializePoseGraph \
      "{filename: '/tmp/m9x6_map'}"

  # Optional pgm/yaml export (needs the nav2 map server installed):
  #   sudo apt install ros-jazzy-nav2-map-server
  #   ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap \
  #       "{name: {data: '/tmp/m9x6_map'}}"

Arguments:
  world:=<path to .sdf>   default: share/M9X6_description/worlds/mapping_room.sdf
  rviz:=false             run headless (no RViz window)
  rviz_config:=<path>     default: share/M9X6_description/config/mapping.rviz
                          (navigation.launch.py overrides this with
                           navigation.rviz to get the goal tool + costmaps)
  use_sim_time:=false     only if you point this at a real robot
  gz_args:=...            full override of gz sim arguments
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    LogInfo,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.events import matches_action
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition


def generate_launch_description():
    """Build the launch description for the mapping stack."""
    share_dir = get_package_share_directory('M9X6_description')

    world = LaunchConfiguration('world')
    use_sim_time = LaunchConfiguration('use_sim_time')
    rviz_enabled = LaunchConfiguration('rviz')
    rviz_config = LaunchConfiguration('rviz_config')
    gz_args = LaunchConfiguration('gz_args')

    # ── Sim world ──────────────────────────────────────────────────────────
    declare_world = DeclareLaunchArgument(
        'world',
        default_value=os.path.join(share_dir, 'worlds', 'mapping_room.sdf'),
        description='Gazebo world for mapping (must load gz-sim-sensors-system)',
    )

    declare_gz_args = DeclareLaunchArgument(
        'gz_args',
        default_value=['-r -v 1 ', world],
        description='Arguments passed to gz sim (default: run the mapping world)',
    )

    declare_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use Gazebo /clock for slam_toolbox and RViz',
    )

    declare_rviz = DeclareLaunchArgument(
        'rviz',
        default_value='true',
        description='Start RViz with the mapping layout',
    )

    declare_rviz_config = DeclareLaunchArgument(
        'rviz_config',
        default_value=os.path.join(share_dir, 'config', 'mapping.rviz'),
        description='RViz layout to load',
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(share_dir, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={'gz_args': gz_args}.items(),
    )

    # ── SLAM ───────────────────────────────────────────────────────────────
    slam_params = os.path.join(share_dir, 'config', 'slam_toolbox_mapping.yaml')

    # slam_toolbox is a LIFECYCLE node: starting it is not enough — it only
    # creates its /scan subscription, /map publisher and map->odom TF after
    # CONFIGURE + ACTIVATE. Without these two transitions the node sits in
    # "unconfigured" and nothing is published (this is what made the first
    # version of this launch look broken while printing no error at all).
    slam = LifecycleNode(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        namespace='',
        output='screen',
        parameters=[
            slam_params,
            {'use_sim_time': use_sim_time},
        ],
    )

    configure_slam = EmitEvent(
        event=ChangeState(
            lifecycle_node_matcher=matches_action(slam),
            transition_id=Transition.TRANSITION_CONFIGURE,
        ),
    )

    activate_slam = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=slam,
            start_state='configuring',
            goal_state='inactive',
            entities=[
                LogInfo(msg='slam_toolbox configured, activating'),
                EmitEvent(event=ChangeState(
                    lifecycle_node_matcher=matches_action(slam),
                    transition_id=Transition.TRANSITION_ACTIVATE,
                )),
            ],
        ),
    )

    # ── RViz ───────────────────────────────────────────────────────────────
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2_mapping',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(rviz_enabled),
        output='screen',
    )

    return LaunchDescription([
        declare_world,
        declare_gz_args,
        declare_sim_time,
        declare_rviz,
        declare_rviz_config,
        gazebo,
        slam,
        configure_slam,
        activate_slam,
        rviz,
    ])
