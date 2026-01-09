#!/usr/bin/env python3
"""
Servo Driver Node for ROS 2

Provides hardware interface between ROS 2 and PCA9685 servo controller.
Subscribes to joint trajectory commands and publishes joint states.

Features:
- Robust error handling
- Graceful degradation to simulation mode
- Thread-safe operation
- Emergency stop support
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.callback_groups import ReentrantCallbackGroup
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory
from std_msgs.msg import Float64MultiArray, Bool
from typing import Dict, List, Optional
import threading

# Import servo hardware with comprehensive fallback
HARDWARE_AVAILABLE = False
ServoArmHardware = None

try:
    from servoarm_description.servo_hardware import ServoArmHardware, ServoConfig
    HARDWARE_AVAILABLE = True
except ImportError:
    pass


class ServoDriverNode(Node):
    """ROS 2 node for controlling servo arm hardware."""

    # Default joint names
    DEFAULT_JOINTS = [
        "joint_1", "joint_2", "joint_3",
        "joint_4", "joint_5", "gripper_left_joint"
    ]

    def __init__(self):
        super().__init__("servo_driver")

        # Thread safety
        self._lock = threading.RLock()
        self._shutdown_requested = False

        # Declare parameters with validation
        self._declare_parameters()

        # Get parameters
        self.i2c_bus = self.get_parameter("i2c_bus").value
        self.i2c_address = self.get_parameter("i2c_address").value
        self.update_rate = max(1.0, self.get_parameter("update_rate").value)
        self.simulation_mode = self.get_parameter("simulation_mode").value
        self.joint_names = self.get_parameter("joint_names").value

        # Validate joint names
        if not self.joint_names:
            self.joint_names = self.DEFAULT_JOINTS
            self.get_logger().warning("No joint names provided, using defaults")

        # Initialize hardware or simulation
        self.hardware: Optional[ServoArmHardware] = None
        self.simulated_positions: Dict[str, float] = {
            name: 0.0 for name in self.joint_names
        }
        self._emergency_stop = False

        # Initialize hardware if available and not in simulation mode
        if not self.simulation_mode and HARDWARE_AVAILABLE:
            self._init_hardware()
        else:
            if not HARDWARE_AVAILABLE:
                self.get_logger().warning(
                    "Hardware module not available - running in simulation mode"
                )
            else:
                self.get_logger().info("Running in simulation mode (as configured)")
            self.simulation_mode = True

        # Create callback group for concurrent callbacks
        callback_group = ReentrantCallbackGroup()

        # Create QoS profiles
        reliable_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE
        )

        # Create publishers
        self.joint_state_pub = self.create_publisher(
            JointState, "joint_states", reliable_qos
        )

        # Create subscribers
        self.trajectory_sub = self.create_subscription(
            JointTrajectory,
            "arm_controller/joint_trajectory",
            self._trajectory_callback,
            reliable_qos,
            callback_group=callback_group
        )

        self.position_cmd_sub = self.create_subscription(
            Float64MultiArray,
            "arm_controller/commands",
            self._position_cmd_callback,
            reliable_qos,
            callback_group=callback_group
        )

        # Emergency stop subscriber
        self.estop_sub = self.create_subscription(
            Bool,
            "emergency_stop",
            self._emergency_stop_callback,
            reliable_qos,
            callback_group=callback_group
        )

        # Create timer for publishing joint states
        period = 1.0 / self.update_rate
        self.state_timer = self.create_timer(
            period, self._publish_joint_state, callback_group=callback_group
        )

        self.get_logger().info(
            f"Servo driver initialized with {len(self.joint_names)} joints "
            f"(simulation_mode={self.simulation_mode})"
        )

    def _declare_parameters(self) -> None:
        """Declare all node parameters with defaults."""
        self.declare_parameter("i2c_bus", 1)
        self.declare_parameter("i2c_address", 0x40)
        self.declare_parameter("update_rate", 50.0)
        self.declare_parameter("simulation_mode", not HARDWARE_AVAILABLE)
        self.declare_parameter("joint_names", self.DEFAULT_JOINTS)

    def _init_hardware(self) -> None:
        """Initialize servo hardware with error handling."""
        try:
            self.hardware = ServoArmHardware(
                i2c_bus=self.i2c_bus,
                address=self.i2c_address
            )
            if self.hardware.initialize():
                self.get_logger().info(
                    f"Hardware initialized successfully on I2C bus {self.i2c_bus} "
                    f"at address 0x{self.i2c_address:02X}"
                )
            else:
                self.get_logger().error("Failed to initialize hardware")
                self.hardware = None
                self.simulation_mode = True
        except Exception as e:
            self.get_logger().error(f"Hardware initialization error: {e}")
            self.hardware = None
            self.simulation_mode = True

    def _emergency_stop_callback(self, msg: Bool) -> None:
        """Handle emergency stop commands."""
        with self._lock:
            if msg.data and not self._emergency_stop:
                self._emergency_stop = True
                if self.hardware:
                    self.hardware.emergency_stop()
                self.get_logger().warning("EMERGENCY STOP ACTIVATED")
            elif not msg.data and self._emergency_stop:
                self._emergency_stop = False
                if self.hardware:
                    self.hardware.release_emergency_stop()
                self.get_logger().info("Emergency stop released")

    def _trajectory_callback(self, msg: JointTrajectory) -> None:
        """Handle incoming trajectory commands."""
        if self._emergency_stop:
            self.get_logger().warning("Ignoring trajectory - emergency stop active")
            return

        if not msg.points:
            self.get_logger().debug("Received empty trajectory")
            return

        # Get the final point
        point = msg.points[-1]

        commands: Dict[str, float] = {}
        for i, name in enumerate(msg.joint_names):
            if i < len(point.positions):
                commands[name] = point.positions[i]

        if commands:
            self._execute_commands(commands)

    def _position_cmd_callback(self, msg: Float64MultiArray) -> None:
        """Handle direct position commands."""
        if self._emergency_stop:
            self.get_logger().warning("Ignoring command - emergency stop active")
            return

        commands: Dict[str, float] = {}
        for i, pos in enumerate(msg.data):
            if i < len(self.joint_names):
                commands[self.joint_names[i]] = pos

        if commands:
            self._execute_commands(commands)

    def _execute_commands(self, commands: Dict[str, float]) -> None:
        """Execute position commands on hardware or simulation."""
        with self._lock:
            if self.hardware and not self.simulation_mode:
                success = self.hardware.write(commands)
                if not success:
                    self.get_logger().warning("Some joint commands failed")
            else:
                # Simulation mode - update internal state
                for name, pos in commands.items():
                    if name in self.simulated_positions:
                        self.simulated_positions[name] = pos

    def _publish_joint_state(self) -> None:
        """Publish current joint states."""
        if self._shutdown_requested:
            return

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.name = list(self.joint_names)

        with self._lock:
            if self.hardware and not self.simulation_mode:
                try:
                    states = self.hardware.read()
                    positions = []
                    velocities = []
                    efforts = []
                    for name in self.joint_names:
                        if name in states:
                            positions.append(states[name].position)
                            velocities.append(states[name].velocity)
                            efforts.append(states[name].effort)
                        else:
                            positions.append(0.0)
                            velocities.append(0.0)
                            efforts.append(0.0)
                    msg.position = positions
                    msg.velocity = velocities
                    msg.effort = efforts
                except Exception as e:
                    self.get_logger().error(f"Error reading joint states: {e}")
                    return
            else:
                msg.position = [
                    self.simulated_positions.get(name, 0.0)
                    for name in self.joint_names
                ]
                msg.velocity = [0.0] * len(self.joint_names)
                msg.effort = [0.0] * len(self.joint_names)

        self.joint_state_pub.publish(msg)

    def shutdown(self) -> None:
        """Cleanup on shutdown."""
        self._shutdown_requested = True
        with self._lock:
            if self.hardware:
                try:
                    self.hardware.shutdown()
                except Exception as e:
                    self.get_logger().error(f"Error during shutdown: {e}")
        self.get_logger().info("Servo driver shutdown complete")


def main(args=None):
    rclpy.init(args=args)

    node = ServoDriverNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Keyboard interrupt received")
    except Exception as e:
        node.get_logger().error(f"Unexpected error: {e}")
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
