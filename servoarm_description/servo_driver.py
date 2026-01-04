#!/usr/bin/env python3
"""
ROS 2 Servo Driver Node for 6DOF Robot Arm with PCA9685

This node subscribes to /joint_states and controls physical servos
via the PCA9685 PWM driver connected over I2C.

Hardware: 6DOF Aluminium Robot Arm with Gripper
Driver: PCA9685 16-Channel PWM Servo Driver
Platform: Raspberry Pi 5 running Ubuntu 24.04 with ROS 2 Jazzy

Usage:
    ros2 run servoarm_description servo_driver
    ros2 launch servoarm_description display.launch.py use_hardware:=true
"""

import math
import sys
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import JointState

# Conditional import for ServoKit - allows running without hardware
HARDWARE_AVAILABLE = False
ServoKit = None

try:
    from adafruit_servokit import ServoKit as _ServoKit
    ServoKit = _ServoKit
    HARDWARE_AVAILABLE = True
except ImportError:
    pass  # Will be handled in node initialization
except Exception:
    pass  # Handle any other import errors gracefully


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

        # Initialize hardware state
        self.kit = None
        self.hardware_ok = False

        # ============================================================
        # CONFIGURATION PARAMETERS
        # ============================================================

        # Joint name to PCA9685 channel mapping
        self.declare_parameter('joint_channel_map', [
            'joint1:0',  # Base rotation -> Channel 0
            'joint2:1',  # Shoulder -> Channel 1
            'joint3:2',  # Elbow -> Channel 2
            'joint4:3',  # Wrist pitch -> Channel 3
            'joint5:4',  # Wrist rotation -> Channel 4
            'joint6:5',  # Gripper -> Channel 5
        ])

        # Servo angle offsets (degrees) - adjust if servo horns are not centered
        self.declare_parameter('servo_offsets', [
            0.0,  # Channel 0 offset
            0.0,  # Channel 1 offset
            0.0,  # Channel 2 offset
            0.0,  # Channel 3 offset
            0.0,  # Channel 4 offset
            0.0,  # Channel 5 offset
        ])

        # Joint angle limits from URDF (in radians)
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
            try:
                joint_name, channel = mapping.split(':')
                self.joint_to_channel[joint_name] = int(channel)
            except ValueError:
                self.get_logger().warn(f'Invalid joint mapping format: {mapping}')

        # Parse servo offsets
        self.servo_offsets = list(self.get_parameter('servo_offsets').value)
        # Ensure we have enough offsets
        while len(self.servo_offsets) < 16:
            self.servo_offsets.append(0.0)

        # Parse joint limits
        joint_limits_list = self.get_parameter('joint_limits').value
        self.joint_limits = {}
        for i, limits in enumerate(joint_limits_list):
            joint_name = f'joint{i + 1}'
            try:
                min_rad, max_rad = limits.split(':')
                self.joint_limits[joint_name] = (float(min_rad), float(max_rad))
            except ValueError:
                self.get_logger().warn(f'Invalid joint limits format: {limits}')
                self.joint_limits[joint_name] = (-1.57, 1.57)

        # Get servo angle limits
        self.servo_min = self.get_parameter('servo_min_angle').value
        self.servo_max = self.get_parameter('servo_max_angle').value

        # Get I2C address
        self.i2c_address = self.get_parameter('i2c_address').value

        # ============================================================
        # INITIALIZE PCA9685
        # ============================================================

        self._init_hardware()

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
        self.get_logger().info('Servo Subscriber Node initialized')
        self.get_logger().info(f'Joint to Channel mapping: {self.joint_to_channel}')
        if self.hardware_ok:
            self.get_logger().info(f'PCA9685 ready at address 0x{self.i2c_address:02X}')
        else:
            self.get_logger().warn('Running in SIMULATION mode (no hardware control)')

    def _init_hardware(self):
        """Initialize PCA9685 hardware with error handling."""
        if not HARDWARE_AVAILABLE:
            self.get_logger().warn(
                'adafruit-servokit library not installed. '
                'Install with: pip3 install adafruit-circuitpython-servokit'
            )
            self.hardware_ok = False
            return

        try:
            self.kit = ServoKit(channels=16, address=self.i2c_address)
            self.hardware_ok = True
            self.get_logger().info(
                f'PCA9685 initialized successfully at I2C address 0x{self.i2c_address:02X}'
            )
        except FileNotFoundError:
            self.get_logger().error(
                'I2C device not found. Ensure I2C is enabled: sudo raspi-config'
            )
            self.hardware_ok = False
        except PermissionError:
            self.get_logger().error(
                'Permission denied for I2C. Add user to i2c group: '
                'sudo usermod -aG i2c $USER'
            )
            self.hardware_ok = False
        except OSError as e:
            self.get_logger().error(f'I2C communication error: {e}')
            self.hardware_ok = False
        except Exception as e:
            self.get_logger().error(f'Failed to initialize PCA9685: {e}')
            self.hardware_ok = False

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
            self.get_logger().warn(f'Unknown joint: {joint_name}', throttle_duration_sec=5.0)
            return 90.0  # Return center position for unknown joints

        joint_min, joint_max = self.joint_limits[joint_name]

        # Clamp input to joint limits
        joint_angle_rad = max(joint_min, min(joint_max, joint_angle_rad))

        # Linear mapping from joint range to servo range (0-180)
        joint_range = joint_max - joint_min
        if abs(joint_range) < 0.001:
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
        # Validate channel
        if channel < 0 or channel > 15:
            self.get_logger().warn(f'Invalid channel: {channel}', throttle_duration_sec=5.0)
            return

        # Final safety clamp
        safe_angle = max(self.servo_min, min(self.servo_max, angle))

        if self.hardware_ok and self.kit is not None:
            try:
                self.kit.servo[channel].angle = safe_angle
            except Exception as e:
                self.get_logger().error(
                    f'Error setting servo {channel}: {e}',
                    throttle_duration_sec=5.0
                )
        else:
            # Simulation mode - log at debug level to avoid spam
            self.get_logger().debug(f'[SIM] Channel {channel} -> {safe_angle:.1f} deg')

    def joint_state_callback(self, msg: JointState):
        """
        Callback for /joint_states messages.

        Processes each joint in the message, maps it to the corresponding
        servo channel, and sets the servo angle.
        """
        if len(msg.name) != len(msg.position):
            self.get_logger().warn(
                'JointState name/position length mismatch',
                throttle_duration_sec=5.0
            )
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

    def center_all_servos(self):
        """Center all servos to 90 degrees (safe position)."""
        if self.hardware_ok and self.kit is not None:
            for channel in self.joint_to_channel.values():
                try:
                    self.kit.servo[channel].angle = 90
                except Exception:
                    pass
            self.get_logger().info('All servos centered to 90 degrees')

    def destroy_node(self):
        """Clean up resources before node destruction."""
        self.get_logger().info('Shutting down servo driver...')
        # Optionally center servos on shutdown
        # self.center_all_servos()
        super().destroy_node()


def main(args=None):
    """Main entry point for the servo driver node."""
    rclpy.init(args=args)

    node = None
    exit_code = 0

    try:
        node = ServoSubscriber()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass  # Normal shutdown via Ctrl+C
    except ExternalShutdownException:
        exit_code = 1  # External shutdown requested
    except Exception as e:
        print(f'Unexpected error: {e}', file=sys.stderr)
        exit_code = 1
    finally:
        # Clean up
        if node is not None:
            node.destroy_node()

        # Only call shutdown if rclpy is still initialized
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass  # Ignore shutdown errors

    return exit_code


if __name__ == '__main__':
    sys.exit(main())
