#!/usr/bin/env python3
"""
Servo Driver Node for ROS 2

Provides hardware interface between ROS 2 and PCA9685 servo controller.
Subscribes to joint trajectory commands and publishes joint states.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from std_msgs.msg import Float64MultiArray
import math
from typing import Dict, List

# Import servo hardware (with fallback for non-Pi systems)
try:
    from servoarm_description.servo_hardware import (
        ServoArmHardware, ServoConfig, ServoType
    )
    HARDWARE_AVAILABLE = True
except ImportError:
    HARDWARE_AVAILABLE = False


class ServoDriverNode(Node):
    """ROS 2 node for controlling servo arm hardware."""

    def __init__(self):
        super().__init__("servo_driver")

        # Declare parameters
        self.declare_parameter("i2c_bus", 1)
        self.declare_parameter("i2c_address", 0x40)
        self.declare_parameter("update_rate", 50.0)
        self.declare_parameter("simulation_mode", not HARDWARE_AVAILABLE)

        # Joint configuration
        self.declare_parameter("joint_names", [
            "joint_1", "joint_2", "joint_3",
            "joint_4", "joint_5", "gripper_left_joint"
        ])

        # Get parameters
        self.i2c_bus = self.get_parameter("i2c_bus").value
        self.i2c_address = self.get_parameter("i2c_address").value
        self.update_rate = self.get_parameter("update_rate").value
        self.simulation_mode = self.get_parameter("simulation_mode").value
        self.joint_names = self.get_parameter("joint_names").value

        # Initialize hardware or simulation
        self.hardware = None
        self.simulated_positions: Dict[str, float] = {
            name: 0.0 for name in self.joint_names
        }

        if not self.simulation_mode and HARDWARE_AVAILABLE:
            self._init_hardware()
        else:
            self.get_logger().info("Running in simulation mode")

        # Create publishers
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)

        self.joint_state_pub = self.create_publisher(
            JointState, "joint_states", qos
        )

        # Create subscribers
        self.trajectory_sub = self.create_subscription(
            JointTrajectory,
            "arm_controller/joint_trajectory",
            self._trajectory_callback,
            qos
        )

        self.position_cmd_sub = self.create_subscription(
            Float64MultiArray,
            "arm_controller/commands",
            self._position_cmd_callback,
            qos
        )

        # Create timer for publishing joint states
        period = 1.0 / self.update_rate
        self.state_timer = self.create_timer(period, self._publish_joint_state)

        self.get_logger().info(
            f"Servo driver initialized with {len(self.joint_names)} joints"
        )

    def _init_hardware(self):
        """Initialize servo hardware."""
        try:
            self.hardware = ServoArmHardware(
                i2c_bus=self.i2c_bus,
                address=self.i2c_address
            )
            if self.hardware.initialize():
                self.get_logger().info("Hardware initialized successfully")
            else:
                self.get_logger().error("Failed to initialize hardware")
                self.simulation_mode = True
        except Exception as e:
            self.get_logger().error(f"Hardware error: {e}")
            self.simulation_mode = True

    def _trajectory_callback(self, msg: JointTrajectory):
        """Handle incoming trajectory commands."""
        if not msg.points:
            return

        # Get the final point (or interpolate for smooth motion)
        point = msg.points[-1]

        commands = {}
        for i, name in enumerate(msg.joint_names):
            if i < len(point.positions):
                commands[name] = point.positions[i]

        self._execute_commands(commands)

    def _position_cmd_callback(self, msg: Float64MultiArray):
        """Handle direct position commands."""
        commands = {}
        for i, pos in enumerate(msg.data):
            if i < len(self.joint_names):
                commands[self.joint_names[i]] = pos

        self._execute_commands(commands)

    def _execute_commands(self, commands: Dict[str, float]):
        """Execute position commands on hardware or simulation."""
        if self.hardware and not self.simulation_mode:
            self.hardware.write(commands)
        else:
            # Simulation mode - just update internal state
            for name, pos in commands.items():
                if name in self.simulated_positions:
                    self.simulated_positions[name] = pos

    def _publish_joint_state(self):
        """Publish current joint states."""
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.joint_names

        if self.hardware and not self.simulation_mode:
            states = self.hardware.read()
            msg.position = [states[name].position for name in self.joint_names]
            msg.velocity = [states[name].velocity for name in self.joint_names]
            msg.effort = [states[name].effort for name in self.joint_names]
        else:
            msg.position = [self.simulated_positions[name] for name in self.joint_names]
            msg.velocity = [0.0] * len(self.joint_names)
            msg.effort = [0.0] * len(self.joint_names)

        self.joint_state_pub.publish(msg)

    def shutdown(self):
        """Cleanup on shutdown."""
        if self.hardware:
            self.hardware.shutdown()
        self.get_logger().info("Servo driver shutdown complete")


def main(args=None):
    rclpy.init(args=args)

    node = ServoDriverNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
