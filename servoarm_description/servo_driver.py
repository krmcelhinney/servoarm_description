#!/usr/bin/env python3
"""
ROS 2 Servo Driver Node for 6DOF Robot Arm with PCA9685

This node subscribes to /joint_states and controls physical servos
via the PCA9685 PWM driver connected over I2C.

Hardware: 6DOF Aluminium Robot Arm with Gripper
Driver: PCA9685 16-Channel PWM Servo Driver
Platform: Raspberry Pi 5 running Ubuntu 24.04 with ROS 2 Jazzy
"""

import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

# Conditional import for ServoKit - allows testing without hardware
try:
    from adafruit_servokit import ServoKit
    HARDWARE_AVAILABLE = True
except ImportError:
    HARDWARE_AVAILABLE = False
    print("WARNING: adafruit-servokit not available. Running in simulation mode.")


class ServoSubscriber(Node):
    """
    ROS 2 Node that subscribes to /joint_states and drives PCA9685 servos.

    Joint to Channel Mapping (from URDF analysis):
        joint1 (Base rotation)   -> Channel 0
        joint2 (Shoulder)        -> Channel 1
        joint3 (Elbow)           -> Channel 2
        joint4 (Wrist pitch)     -> Channel 3
        joint5 (Wrist rotation)  -> Channel 4
        joint6 (Gripper)         -> Channel 5
        joint7 mimics joint6, so no separate channel needed
    """

    def __init__(self):
        super().__init__('servo_subscriber')

        # ============================================================
        # CONFIGURATION PARAMETERS
        # ============================================================

        # Joint name to PCA9685 channel mapping
        # Modify these channel assignments based on your wiring
        self.declare_parameter('joint_channel_map', [
            'joint1:0',  # Base rotation -> Channel 0
            'joint2:1',  # Shoulder -> Channel 1
            'joint3:2',  # Elbow -> Channel 2
            'joint4:3',  # Wrist pitch -> Channel 3
            'joint5:4',  # Wrist rotation -> Channel 4
            'joint6:5',  # Gripper -> Channel 5
        ])

        # Servo angle offsets (degrees) - adjust if servo horns are not centered
        # Positive offset rotates servo clockwise, negative counter-clockwise
        self.declare_parameter('servo_offsets', [
            0.0,  # Channel 0 offset
            0.0,  # Channel 1 offset
            0.0,  # Channel 2 offset
            0.0,  # Channel 3 offset
            0.0,  # Channel 4 offset
            0.0,  # Channel 5 offset
        ])

        # Joint angle limits from URDF (in radians) - used for proper mapping
        # Format: [min_rad, max_rad] for each joint
        self.declare_parameter('joint_limits', [
            '1.56:4.68',    # joint1: base rotation
            '0.0:3.12',     # joint2: shoulder
            '-1.7:1.7',     # joint3: elbow
            '-1.7:1.7',     # joint4: wrist pitch
            '-3.17:0.0',    # joint5: wrist rotation
            '-0.5:0.0',     # joint6: gripper
        ])

        # Servo physical limits (degrees)
        self.declare_parameter('servo_min_angle', 0.0)
        self.declare_parameter('servo_max_angle', 180.0)

        # PCA9685 I2C address (default 0x40)
        self.declare_parameter('i2c_address', 0x40)

        # ============================================================
        # PARSE PARAMETERS
        # ============================================================

        # Parse joint-to-channel mapping
        joint_channel_list = self.get_parameter('joint_channel_map').value
        self.joint_to_channel = {}
        for mapping in joint_channel_list:
            joint_name, channel = mapping.split(':')
            self.joint_to_channel[joint_name] = int(channel)

        # Parse servo offsets
        self.servo_offsets = self.get_parameter('servo_offsets').value

        # Parse joint limits
        joint_limits_list = self.get_parameter('joint_limits').value
        self.joint_limits = {}
        for i, limits in enumerate(joint_limits_list):
            joint_name = f'joint{i + 1}'
            min_rad, max_rad = limits.split(':')
            self.joint_limits[joint_name] = (float(min_rad), float(max_rad))

        # Get servo angle limits
        self.servo_min = self.get_parameter('servo_min_angle').value
        self.servo_max = self.get_parameter('servo_max_angle').value

        # Get I2C address
        i2c_address = self.get_parameter('i2c_address').value

        # ============================================================
        # INITIALIZE PCA9685
        # ============================================================

        if HARDWARE_AVAILABLE:
            try:
                self.kit = ServoKit(channels=16, address=i2c_address)
                self.get_logger().info(f'PCA9685 initialized at address 0x{i2c_address:02X}')
                self.hardware_ok = True
            except Exception as e:
                self.get_logger().error(f'Failed to initialize PCA9685: {e}')
                self.hardware_ok = False
        else:
            self.kit = None
            self.hardware_ok = False
            self.get_logger().warn('Running in simulation mode (no hardware)')

        # ============================================================
        # CREATE SUBSCRIBER
        # ============================================================

        self.subscription = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            10  # QoS depth
        )

        # Log configuration
        self.get_logger().info('Servo Subscriber Node started')
        self.get_logger().info(f'Joint to Channel mapping: {self.joint_to_channel}')
        self.get_logger().info(f'Servo offsets: {self.servo_offsets}')

    def radians_to_degrees(self, radians: float) -> float:
        """Convert radians to degrees."""
        return radians * (180.0 / math.pi)

    def map_joint_to_servo(self, joint_name: str, joint_angle_rad: float) -> float:
        """
        Map a joint angle (radians) to a servo angle (degrees 0-180).

        This function:
        1. Gets the joint's min/max limits from URDF
        2. Maps the joint angle proportionally to 0-180 servo range
        3. Applies the channel offset
        4. Clamps to safe servo limits
        """
        if joint_name not in self.joint_limits:
            self.get_logger().warn(f'Unknown joint: {joint_name}')
            return 90.0  # Return center position for unknown joints

        joint_min, joint_max = self.joint_limits[joint_name]

        # Clamp input to joint limits
        joint_angle_rad = max(joint_min, min(joint_max, joint_angle_rad))

        # Linear mapping from joint range to servo range (0-180)
        # servo_angle = (joint_angle - joint_min) / (joint_max - joint_min) * 180
        joint_range = joint_max - joint_min
        if joint_range == 0:
            servo_angle = 90.0
        else:
            normalized = (joint_angle_rad - joint_min) / joint_range
            servo_angle = normalized * (self.servo_max - self.servo_min) + self.servo_min

        # Apply offset for this channel
        channel = self.joint_to_channel.get(joint_name, 0)
        if channel < len(self.servo_offsets):
            servo_angle += self.servo_offsets[channel]

        # Safety clamp to servo limits
        servo_angle = max(self.servo_min, min(self.servo_max, servo_angle))

        return servo_angle

    def set_servo_angle(self, channel: int, angle: float):
        """
        Set a servo to a specific angle with safety checks.

        Args:
            channel: PCA9685 channel (0-15)
            angle: Desired angle in degrees (0-180)
        """
        # Final safety clamp
        safe_angle = max(self.servo_min, min(self.servo_max, angle))

        if self.hardware_ok and self.kit is not None:
            try:
                self.kit.servo[channel].angle = safe_angle
            except Exception as e:
                self.get_logger().error(f'Error setting servo {channel}: {e}')
        else:
            # Simulation mode - just log
            self.get_logger().debug(f'[SIM] Channel {channel} -> {safe_angle:.1f} deg')

    def joint_state_callback(self, msg: JointState):
        """
        Callback for /joint_states messages.

        Processes each joint in the message, maps it to the corresponding
        servo channel, and sets the servo angle.
        """
        if len(msg.name) != len(msg.position):
            self.get_logger().warn('JointState name/position length mismatch')
            return

        for i, joint_name in enumerate(msg.name):
            # Check if this joint should be controlled
            if joint_name not in self.joint_to_channel:
                continue

            channel = self.joint_to_channel[joint_name]
            joint_angle_rad = msg.position[i]

            # Convert and map to servo angle
            servo_angle = self.map_joint_to_servo(joint_name, joint_angle_rad)

            # Set the servo
            self.set_servo_angle(channel, servo_angle)

            # Log for debugging (at debug level to avoid spam)
            self.get_logger().debug(
                f'{joint_name}: {joint_angle_rad:.3f} rad -> '
                f'{servo_angle:.1f} deg (Ch {channel})'
            )


def main(args=None):
    """Main entry point for the servo driver node."""
    rclpy.init(args=args)

    node = ServoSubscriber()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Shutting down servo driver...')
    finally:
        # Center all servos on shutdown (optional safety measure)
        if node.hardware_ok and node.kit is not None:
            for channel in node.joint_to_channel.values():
                try:
                    node.kit.servo[channel].angle = 90
                except Exception:
                    pass

        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
