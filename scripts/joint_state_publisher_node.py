#!/usr/bin/env python3
"""
Custom Joint State Publisher for ServoArm

Publishes joint states for visualization and control.
Handles mimic joints and provides GUI-free operation.

Features:
- Configurable joint names and mimic relationships
- Thread-safe state updates
- Proper ROS 2 Jazzy compatibility
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.callback_groups import ReentrantCallbackGroup
from sensor_msgs.msg import JointState
from typing import Dict, List, Tuple
import threading


class JointStatePublisherNode(Node):
    """Publishes joint states for the servo arm."""

    DEFAULT_JOINTS = [
        "joint_1", "joint_2", "joint_3",
        "joint_4", "joint_5", "gripper_left_joint"
    ]

    # Mimic joint configuration: (source_joint, multiplier, offset)
    DEFAULT_MIMIC_CONFIG: Dict[str, Tuple[str, float, float]] = {
        "gripper_right_joint": ("gripper_left_joint", -1.0, 0.0)
    }

    def __init__(self):
        super().__init__("joint_state_publisher_custom")

        self._lock = threading.RLock()

        # Parameters
        self.declare_parameter("publish_rate", 50.0)
        self.declare_parameter("joint_names", self.DEFAULT_JOINTS)
        self.declare_parameter("default_positions", [0.0, 0.0, 0.0, 0.0, 0.0, 0.0])

        # Get parameters
        rate = max(1.0, self.get_parameter("publish_rate").value)
        self.joint_names: List[str] = self.get_parameter("joint_names").value
        default_pos: List[float] = self.get_parameter("default_positions").value

        # Validate
        if not self.joint_names:
            self.joint_names = self.DEFAULT_JOINTS
            self.get_logger().warning("No joint names provided, using defaults")

        # Initialize positions
        self.positions: Dict[str, float] = {}
        for i, name in enumerate(self.joint_names):
            self.positions[name] = default_pos[i] if i < len(default_pos) else 0.0

        # Mimic joint configuration
        self.mimic_config = self.DEFAULT_MIMIC_CONFIG.copy()

        # Callback group
        callback_group = ReentrantCallbackGroup()

        # Publisher
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(JointState, "joint_states", qos)

        # Subscriber for commanded positions
        self.cmd_sub = self.create_subscription(
            JointState,
            "joint_commands",
            self._cmd_callback,
            qos,
            callback_group=callback_group
        )

        # Timer
        self.timer = self.create_timer(
            1.0 / rate,
            self._publish,
            callback_group=callback_group
        )

        self.get_logger().info(
            f"Joint state publisher started with {len(self.joint_names)} joints"
        )

    def _cmd_callback(self, msg: JointState) -> None:
        """Update positions from commands."""
        with self._lock:
            for i, name in enumerate(msg.name):
                if name in self.positions and i < len(msg.position):
                    self.positions[name] = msg.position[i]

    def _publish(self) -> None:
        """Publish current joint states."""
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"

        with self._lock:
            # Add main joints
            all_names: List[str] = list(self.joint_names)
            all_positions: List[float] = [
                self.positions.get(name, 0.0) for name in self.joint_names
            ]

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

    def set_joint_position(self, joint_name: str, position: float) -> bool:
        """Set position for a specific joint."""
        with self._lock:
            if joint_name in self.positions:
                self.positions[joint_name] = position
                return True
            return False

    def get_joint_position(self, joint_name: str) -> float:
        """Get position for a specific joint."""
        with self._lock:
            return self.positions.get(joint_name, 0.0)


def main(args=None):
    rclpy.init(args=args)
    node = JointStatePublisherNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Keyboard interrupt received")
    except Exception as e:
        node.get_logger().error(f"Unexpected error: {e}")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
