from launch_ros.actions import Node
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition, UnlessCondition
import xacro
import os
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    # ── Package directory ─────────────────────────────────────────────────
    # Gets the install path of M9X6_description so we can reference
    # files inside it (urdf, config) without hardcoding absolute paths
    share_dir = get_package_share_directory('M9X6_description')

    # ── Parse URDF from xacro ─────────────────────────────────────────────
    # xacro.process_file() expands all xacro macros and includes
    # (materials.xacro, M9X6.gazebo, M9X6.ros2control) into one URDF string
    xacro_file = os.path.join(share_dir, 'urdf', 'M9X6.xacro')
    robot_description_config = xacro.process_file(xacro_file)
    robot_urdf = robot_description_config.toxml()

    # ── RViz config ───────────────────────────────────────────────────────
    # Saved RViz layout — Fixed Frame, RobotModel display, camera position
    rviz_config_file = os.path.join(share_dir, 'config', 'display.rviz')

    # ── GUI argument ──────────────────────────────────────────────────────
    # When gui:=True  → launches joint_state_publisher_gui (slider control)
    # When gui:=False → launches joint_state_publisher     (zero positions)
    # COMMENTED OUT — we use hexapod_ik_node to publish /joint_states
    # instead of joint_state_publisher, so this arg is not needed
    # gui_arg = DeclareLaunchArgument(
    #     name='gui',
    #     default_value='True'
    # )

    # show_gui = LaunchConfiguration('gui')

    # ── Robot State Publisher ─────────────────────────────────────────────
    # Reads /joint_states + robot_description → broadcasts TF tree
    # Every link's pose in RViz comes from this node
    # Must start before IK node so TF is ready when joint_states arrive
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[
            {'robot_description': robot_urdf}
        ]
    )

    # ── Joint State Publisher (no GUI) ────────────────────────────────────
    # Publishes zero positions for all joints — used for static visualization
    # COMMENTED OUT — hexapod_ik_node handles /joint_states instead
    # joint_state_publisher_node = Node(
    #     condition=UnlessCondition(show_gui),
    #     package='joint_state_publisher',
    #     executable='joint_state_publisher',
    #     name='joint_state_publisher'
    # )

    # ── Joint State Publisher GUI ─────────────────────────────────────────
    # Slider GUI to manually move joints — useful for URDF debugging
    # COMMENTED OUT — hexapod_ik_node handles /joint_states instead
    # joint_state_publisher_gui_node = Node(
    #     condition=IfCondition(show_gui),
    #     package='joint_state_publisher_gui',
    #     executable='joint_state_publisher_gui',
    #     name='joint_state_publisher_gui'
    # )

    # ── RViz2 ─────────────────────────────────────────────────────────────
    # Visualization — loads saved config from display.rviz
    # Shows RobotModel, TF frames, Grid
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_file],
        output='screen'
    )

    # ── Launch Description ────────────────────────────────────────────────
    # Only RSP + RViz launched here.
    # Run separately after this launch:
    #   ros2 run M9X6_control hexapod_ik_node
    #   ros2 run M9X6_control gait_controller_node
    #   ros2 topic pub /cmd_vel geometry_msgs/msg/Twist ...
    return LaunchDescription([
        # gui_arg,                        # not needed — ik node drives joints
        robot_state_publisher_node,       # TF tree broadcaster
        # joint_state_publisher_node,     # replaced by hexapod_ik_node
        # joint_state_publisher_gui_node, # replaced by hexapod_ik_node
        rviz_node,                        # visualization
    ])