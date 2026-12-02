#!/usr/bin/env python3
"""
joint_cmd_relay.py
------------------
Relay node: reads /joint_states (from hexapod_ik_node) and fans out
each joint angle to /M9X6/<joint_name>/cmd_pos (std_msgs/Float64).

ros_gz_bridge then picks those up and forwards to Gazebo's
JointPositionController plugin which physically moves the joints.

Pipeline:
  hexapod_ik_node
      ↓ /joint_states  [sensor_msgs/JointState]
  joint_cmd_relay
      ↓ /M9X6/<joint>/cmd_pos  [std_msgs/Float64]  × 18
  ros_gz_bridge
      ↓ gz.msgs.Double
  Gazebo JointPositionController
      ↓ joint moves ✅
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

# All 18 joint names — must match URDF and hexapod_ik_node JOINT_NAMES exactly
JOINT_NAMES = [
    "hip_joint1",  "femur_joint1",  "foot_joint1",
    "hip_joint2",  "femur_joint2",  "foot_joint2",
    "hip_joint3",  "femur_joint3",  "foot_joint3",
    "hip_joint4",  "femur_joint4",  "foot_joint4",
    "hip_joint5",  "femur_joint5",  "foot_joint5",
    "hip_joint6",  "femur_joint6",  "foot_joint6",
]

ROBOT_NAME = "M9X6"   # must match -name in spawn and plugin topics


class JointCmdRelay(Node):

    def __init__(self):
        super().__init__('joint_cmd_relay')

        # Create one Float64 publisher per joint
        self._pubs: dict[str, rclpy.publisher.Publisher] = {}
        for name in JOINT_NAMES:
            topic = f'/{ROBOT_NAME}/{name}/cmd_pos'
            self._pubs[name] = self.create_publisher(Float64, topic, 10)

        # Subscribe to /joint_states from IK node
        self._sub = self.create_subscription(
            JointState,
            '/joint_states',
            self._on_joint_states,
            10,
        )

        self.get_logger().info('joint_cmd_relay ready')
        self.get_logger().info(f'  Listening : /joint_states')
        self.get_logger().info(f'  Publishing: /{ROBOT_NAME}/<joint>/cmd_pos  × {len(JOINT_NAMES)}')

    def _on_joint_states(self, msg: JointState):
        """Fan out each joint angle to its Gazebo cmd_pos topic."""
        # Build name→position map from incoming message
        pos_map = dict(zip(msg.name, msg.position))

        for name in JOINT_NAMES:
            if name not in pos_map:
                continue
            out = Float64()
            out.data = float(pos_map[name])
            self._pubs[name].publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = JointCmdRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('joint_cmd_relay stopped.')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()