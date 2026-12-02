#!/usr/bin/env python3
"""Publish neutral joint states for RViz-only visualization."""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


JOINT_NAMES = [
    f'{joint}_joint{leg}'
    for leg in range(1, 7)
    for joint in ('hip', 'femur', 'foot')
]


class StaticJointStates(Node):
    def __init__(self):
        super().__init__('static_joint_states')
        self.publisher = self.create_publisher(JointState, '/joint_states', 10)
        self.timer = self.create_timer(0.05, self.publish_states)

    def publish_states(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = JOINT_NAMES
        msg.position = [0.0] * len(JOINT_NAMES)
        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = StaticJointStates()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
