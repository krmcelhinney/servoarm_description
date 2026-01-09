#!/usr/bin/env python3
"""
Custom Joint State Publisher for ServoArm

Publishes joint states for visualization and control.
Handles mimic joints and provides GUI-free operation.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
import math


class JointStatePublisherNode(Node):
    """Publishes joint states for the servo arm."""

    def __init__(self):
        super().__init__("joint_state_publisher_custom")

        # Parameters
        self.declare_parameter("publish_rate", 50.0)
        self.declare_parameter("joint_names", [
            "joint_1", "joint_2", "joint_3",
            "joint_4", "joint_5", "gripper_left_joint"
        ])
        self.declare_parameter("mimic_joints", ["gripper_right_joint"])
        self.declare_parameter("default_positions", [0.0, 0.0, 0.0, 0.0, 0.0, 0.0])

        # Get parameters
        rate = self.get_parameter("publish_rate").value
        self.joint_names = self.get_parameter("joint_names").value
        self.mimic_joints = self.get_parameter("mimic_joints").value
        default_pos = self.get_parameter("default_positions").value

        # Initialize positions
        self.positions = {
            name: default_pos[i] if i < len(default_pos) else 0.0
            for i, name in enumerate(self.joint_names)
        }

        # Mimic joint configuration (gripper_right mirrors gripper_left)
        self.mimic_config = {
            "gripper_right_joint": ("gripper_left_joint", -1.0, 0.0)
        }

        # Publisher
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(JointState, "joint_states", qos)

        # Subscriber for commanded positions
        self.cmd_sub = self.create_subscription(
            JointState,
            "joint_commands",
            self._cmd_callback,
            qos
        )

        # Timer
        self.timer = self.create_timer(1.0 / rate, self._publish)

        self.get_logger().info(
            f"Joint state publisher started with {len(self.joint_names)} joints"
        )

    def _cmd_callback(self, msg: JointState):
        """Update positions from commands."""
        for i, name in enumerate(msg.name):
            if name in self.positions and i < len(msg.position):
                self.positions[name] = msg.position[i]

    def _publish(self):
        """Publish current joint states."""
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()

        # Add main joints
        all_names = list(self.joint_names)
        all_positions = [self.positions[name] for name in self.joint_names]

        # Add mimic joints
        for mimic_name, (source, multiplier, offset) in self.mimic_config.items():
            if source in self.positions:
                all_names.append(mimic_name)
                all_positions.append(self.positions[source] * multiplier + offset)

        msg.name = all_names
        msg.position = all_positions
        msg.velocity = [0.0] * len(all_names)
        msg.effort = [0.0] * len(all_names)

        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = JointStatePublisherNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
