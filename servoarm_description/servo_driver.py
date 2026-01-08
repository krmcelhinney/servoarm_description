#!/usr/bin/env python3
"""
Advanced Servo Driver with Smoothing for 6DOF Robot Arm

This node bridges MoveIt 2 and the PCA9685 servo driver with advanced
motion smoothing to prevent jerky movements that could damage the arm.

Smoothing Algorithms Available:
1. Linear Clamped - Simple max-step limiting (user requested)
2. SmoothStep    - Hermite interpolation (S-curve, best quality)
3. Exponential   - Low-pass filter smoothing
4. CriticalDamp  - Critically damped spring (no oscillation)

Hardware: 6DOF Aluminium Robot Arm with MG995/MG996R Servos
Driver: PCA9685 16-Channel PWM Servo Driver
Platform: Raspberry Pi 5 + Ubuntu 24.04 + ROS 2 Jazzy

Usage:
    ros2 run servoarm_description servo_driver
    ros2 launch servoarm_description moveit.launch.py use_hardware:=true
"""

import math
import sys
import time
from dataclasses import dataclass
from typing import Dict, Optional
from enum import Enum

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import JointState

# Conditional import for ServoKit
HARDWARE_AVAILABLE = False
ServoKit = None

try:
    from adafruit_servokit import ServoKit as _ServoKit
    ServoKit = _ServoKit
    HARDWARE_AVAILABLE = True
except ImportError:
    pass
except Exception:
    pass


class SmoothingAlgorithm(Enum):
    """Available smoothing algorithms."""
    LINEAR = "linear"
    SMOOTHSTEP = "smoothstep"
    EXPONENTIAL = "exponential"
    CRITICAL_DAMP = "critical_damp"


@dataclass
class JointStateInternal:
    """Internal state for a single joint with smoothing data."""
    # Current state
    current_angle: float = 90.0      # Current servo angle (degrees)
    target_angle: float = 90.0       # Target angle from ROS (degrees)
    velocity: float = 0.0            # Current velocity (deg/s) for critical damping
    last_update: float = 0.0         # Timestamp of last update

    # Joint configuration
    channel: int = 0                 # PCA9685 channel
    offset: float = 0.0              # Mechanical offset (degrees)
    min_limit: float = 0.0           # Min servo angle (degrees)
    max_limit: float = 180.0         # Max servo angle (degrees)

    # URDF limits (radians)
    urdf_min: float = -1.57
    urdf_max: float = 1.57


class ServoSmootherNode(Node):
    """
    ROS 2 Node that provides smooth servo control for the robot arm.

    Subscribes to /joint_states and smoothly moves servos to target positions
    using configurable smoothing algorithms to prevent mechanical damage.

    The smoothing prevents:
    - Sudden jerky movements that stress gears
    - Overcurrent from instant acceleration
    - Mechanical resonance and vibration
    """

    def __init__(self):
        super().__init__('servo_driver')

        # Initialize hardware state
        self.kit: Optional[object] = None
        self.hardware_ok = False

        # Joint states dictionary: joint_name -> JointStateInternal
        self.joints: Dict[str, JointStateInternal] = {}

        # Timing
        self.last_loop_time = time.time()

        # ============================================================
        # DECLARE PARAMETERS
        # ============================================================

        # Smoothing configuration
        self.declare_parameter('smoothing_algorithm', 'smoothstep')
        self.declare_parameter('max_step_degrees', 0.5)      # Max degrees per loop
        self.declare_parameter('loop_rate_hz', 50.0)         # Control loop frequency
        self.declare_parameter('smoothing_factor', 0.15)     # For exponential (0.05-0.3)
        self.declare_parameter('damping_ratio', 1.0)         # 1.0 = critical damping
        self.declare_parameter('natural_frequency', 5.0)     # Hz, for spring model

        # Hardware configuration
        self.declare_parameter('i2c_address', 0x40)
        self.declare_parameter('servo_min_angle', 0.0)
        self.declare_parameter('servo_max_angle', 180.0)

        # Joint configuration
        self.declare_parameter('joint_channel_map', [
            'joint1:0',  # Base rotation
            'joint2:1',  # Shoulder
            'joint3:2',  # Elbow
            'joint4:3',  # Wrist pitch
            'joint5:4',  # Wrist rotation
            'joint6:5',  # Gripper
        ])
        self.declare_parameter('servo_offsets', [0.0, 0.0, 0.0, 0.0, 0.0, 0.0])

        # URDF joint limits (radians) - for proper angle mapping
        self.declare_parameter('joint_limits', [
            '1.56:4.68',    # joint1: base rotation
            '0.0:3.12',     # joint2: shoulder
            '-1.7:1.7',     # joint3: elbow
            '-1.7:1.7',     # joint4: wrist pitch
            '-3.17:0.0',    # joint5: wrist rotation
            '-0.5:0.0',     # joint6: gripper
        ])

        # ============================================================
        # LOAD PARAMETERS
        # ============================================================

        # Get smoothing algorithm
        algo_str = self.get_parameter('smoothing_algorithm').value
        try:
            self.smoothing_algo = SmoothingAlgorithm(algo_str.lower())
        except ValueError:
            self.get_logger().warn(f'Unknown algorithm "{algo_str}", using smoothstep')
            self.smoothing_algo = SmoothingAlgorithm.SMOOTHSTEP

        self.max_step = self.get_parameter('max_step_degrees').value
        self.loop_rate = self.get_parameter('loop_rate_hz').value
        self.smoothing_factor = self.get_parameter('smoothing_factor').value
        self.damping_ratio = self.get_parameter('damping_ratio').value
        self.natural_freq = self.get_parameter('natural_frequency').value

        # Hardware config
        self.i2c_address = self.get_parameter('i2c_address').value
        self.servo_min = self.get_parameter('servo_min_angle').value
        self.servo_max = self.get_parameter('servo_max_angle').value

        # Parse joint configuration
        self._parse_joint_config()

        # ============================================================
        # INITIALIZE HARDWARE
        # ============================================================

        self._init_hardware()

        # ============================================================
        # CREATE SUBSCRIBER AND CONTROL TIMER
        # ============================================================

        # QoS for reliable joint state reception
        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        self.subscription = self.create_subscription(
            JointState,
            '/joint_states',
            self._joint_state_callback,
            qos
        )

        # Control loop timer - runs at loop_rate_hz
        timer_period = 1.0 / self.loop_rate
        self.timer = self.create_timer(timer_period, self._control_loop)

        # Log startup info
        self._log_startup_info()

    def _parse_joint_config(self):
        """Parse joint configuration from parameters."""
        channel_map = self.get_parameter('joint_channel_map').value
        offsets = list(self.get_parameter('servo_offsets').value)
        limits = self.get_parameter('joint_limits').value

        # Extend offsets if needed
        while len(offsets) < 16:
            offsets.append(0.0)

        for i, mapping in enumerate(channel_map):
            try:
                joint_name, channel_str = mapping.split(':')
                channel = int(channel_str)

                # Parse URDF limits
                urdf_min, urdf_max = -1.57, 1.57
                if i < len(limits):
                    parts = limits[i].split(':')
                    if len(parts) == 2:
                        urdf_min, urdf_max = float(parts[0]), float(parts[1])

                # Create joint state
                self.joints[joint_name] = JointStateInternal(
                    channel=channel,
                    offset=offsets[channel] if channel < len(offsets) else 0.0,
                    min_limit=self.servo_min,
                    max_limit=self.servo_max,
                    urdf_min=urdf_min,
                    urdf_max=urdf_max,
                    current_angle=90.0,
                    target_angle=90.0,
                    velocity=0.0,
                )
            except ValueError as e:
                self.get_logger().warn(f'Invalid joint mapping "{mapping}": {e}')

    def _init_hardware(self):
        """Initialize PCA9685 hardware with comprehensive error handling."""
        if not HARDWARE_AVAILABLE:
            self.get_logger().warn(
                'adafruit-servokit not installed. '
                'Install: pip3 install adafruit-circuitpython-servokit'
            )
            self.hardware_ok = False
            return

        try:
            self.kit = ServoKit(channels=16, address=self.i2c_address)
            self.hardware_ok = True
            self.get_logger().info(
                f'PCA9685 initialized at 0x{self.i2c_address:02X}'
            )
            # Initialize all servos to center position
            self._center_all_servos()
        except FileNotFoundError:
            self.get_logger().error(
                'I2C device not found. Enable with: sudo raspi-config → Interface → I2C'
            )
            self.hardware_ok = False
        except PermissionError:
            self.get_logger().error(
                'I2C permission denied. Run: sudo usermod -aG i2c $USER && reboot'
            )
            self.hardware_ok = False
        except OSError as e:
            self.get_logger().error(f'I2C communication error: {e}')
            self.hardware_ok = False
        except Exception as e:
            self.get_logger().error(f'PCA9685 initialization failed: {e}')
            self.hardware_ok = False

        if not self.hardware_ok:
            self.get_logger().warn('Running in SIMULATION mode (no hardware)')

    def _log_startup_info(self):
        """Log startup configuration for debugging."""
        self.get_logger().info('=' * 60)
        self.get_logger().info('  SERVO DRIVER WITH MOTION SMOOTHING')
        self.get_logger().info('=' * 60)
        self.get_logger().info(f'  Algorithm:    {self.smoothing_algo.value.upper()}')
        self.get_logger().info(f'  Max Step:     {self.max_step}° per loop')
        self.get_logger().info(f'  Loop Rate:    {self.loop_rate} Hz')
        self.get_logger().info(f'  Max Velocity: {self.max_step * self.loop_rate}°/sec')
        self.get_logger().info(f'  Joints:       {list(self.joints.keys())}')
        self.get_logger().info(f'  Hardware:     {"CONNECTED" if self.hardware_ok else "SIMULATION"}')
        self.get_logger().info('=' * 60)

    # ================================================================
    # SMOOTHING ALGORITHMS
    # ================================================================

    def _smooth_linear_clamped(self, current: float, target: float,
                               max_step: float) -> float:
        """
        Linear Clamped Interpolation (User Requested Algorithm)

        Logic:
        1. Calculate delta = target - current
        2. If |delta| > max_step: move by max_step in correct direction
        3. Otherwise: move directly to target

        This is the simplest smoothing - limits maximum movement per step.
        """
        delta = target - current

        if abs(delta) <= max_step:
            # Close enough - go directly to target
            return target
        else:
            # Clamp the step to max_step
            step = max_step if delta > 0 else -max_step
            return current + step

    def _smooth_smoothstep(self, current: float, target: float,
                           max_step: float) -> float:
        """
        SmoothStep (Hermite) Interpolation

        Uses Ken Perlin's smoothstep function for S-curve motion.
        Provides smooth acceleration at start and deceleration at end.

        Mathematical basis:
        - t is normalized progress [0, 1]
        - smoothstep(t) = 3t² - 2t³
        - Derivative is 0 at t=0 and t=1 (smooth start/stop)
        """
        delta = target - current

        if abs(delta) < 0.01:  # Dead zone to prevent jitter
            return target

        # Normalize distance to [0, 1] range
        # Use larger range for smoother transitions
        max_range = max_step * 15.0  # Full movement over ~15 iterations

        t = min(1.0, abs(delta) / max_range)

        # SmoothStep function: 3t² - 2t³
        smooth_factor = t * t * (3.0 - 2.0 * t)

        # Calculate step size (minimum 5% of max_step for responsiveness)
        step = max_step * max(0.05, smooth_factor)

        if abs(delta) <= step:
            return target
        return current + step * (1.0 if delta > 0 else -1.0)

    def _smooth_smootherstep(self, current: float, target: float,
                             max_step: float) -> float:
        """
        SmootherStep (Ken Perlin's Improved Smoothstep)

        Even smoother than smoothstep - has zero first AND second derivatives
        at endpoints, eliminating any perceivable jerk.

        Mathematical basis:
        - smootherstep(t) = 6t⁵ - 15t⁴ + 10t³
        - First derivative = 30t⁴ - 60t³ + 30t² = 0 at t=0,1
        - Second derivative = 120t³ - 180t² + 60t = 0 at t=0,1
        """
        delta = target - current

        if abs(delta) < 0.01:
            return target

        max_range = max_step * 20.0  # Full movement over ~20 iterations
        t = min(1.0, abs(delta) / max_range)

        # SmootherStep: 6t⁵ - 15t⁴ + 10t³
        smooth_factor = t * t * t * (t * (t * 6.0 - 15.0) + 10.0)

        # Minimum 3% of max_step
        step = max_step * max(0.03, smooth_factor)

        if abs(delta) <= step:
            return target
        return current + step * (1.0 if delta > 0 else -1.0)

    def _smooth_exponential(self, current: float, target: float,
                            factor: float, max_step: float) -> float:
        """
        Exponential Smoothing (Low-Pass Filter)

        Implements first-order IIR low-pass filter:
        output = current + factor * (target - current)

        Properties:
        - Lower factor = smoother but slower response
        - Never overshoots target
        - Asymptotically approaches target

        Typical values: 0.05 (very smooth) to 0.3 (responsive)
        """
        # Calculate the smoothed position
        smoothed = current + factor * (target - current)

        # Safety: still clamp to max_step
        delta = smoothed - current
        if abs(delta) > max_step:
            return current + max_step * (1.0 if delta > 0 else -1.0)

        return smoothed

    def _smooth_critical_damp(self, joint: JointStateInternal,
                              target: float, dt: float) -> float:
        """
        Critically Damped Spring Smoothing

        Models the servo as a mass-spring-damper system with critical damping.
        This provides the fastest possible response WITHOUT oscillation.

        Physics model:
        - ẍ = -2ζω₀ẋ - ω₀²(x - target)
        - ζ = 1.0 (critical damping)
        - ω₀ = natural frequency

        Properties:
        - No overshoot
        - Fastest settling without oscillation
        - Smooth velocity profile
        """
        omega = self.natural_freq * 2.0 * math.pi  # Angular frequency
        zeta = self.damping_ratio  # 1.0 = critical damping

        current = joint.current_angle
        velocity = joint.velocity

        # Position error
        error = target - current

        # Spring-damper acceleration: a = -2ζω₀v - ω₀²e
        # Rearranged for target tracking: a = ω₀²(target - x) - 2ζω₀v
        accel = omega * omega * error - 2.0 * zeta * omega * velocity

        # Semi-implicit Euler integration (stable)
        new_velocity = velocity + accel * dt
        new_position = current + new_velocity * dt

        # Clamp velocity for safety
        max_velocity = self.max_step * self.loop_rate
        new_velocity = max(-max_velocity, min(max_velocity, new_velocity))

        # Update joint velocity for next iteration
        joint.velocity = new_velocity

        return new_position

    def _apply_smoothing(self, joint: JointStateInternal,
                         target: float, dt: float) -> float:
        """Apply the configured smoothing algorithm."""
        current = joint.current_angle

        if self.smoothing_algo == SmoothingAlgorithm.LINEAR:
            return self._smooth_linear_clamped(current, target, self.max_step)

        elif self.smoothing_algo == SmoothingAlgorithm.SMOOTHSTEP:
            # Use smootherstep for best quality
            return self._smooth_smootherstep(current, target, self.max_step)

        elif self.smoothing_algo == SmoothingAlgorithm.EXPONENTIAL:
            return self._smooth_exponential(
                current, target, self.smoothing_factor, self.max_step
            )

        elif self.smoothing_algo == SmoothingAlgorithm.CRITICAL_DAMP:
            return self._smooth_critical_damp(joint, target, dt)

        # Fallback
        return current

    # ================================================================
    # ANGLE CONVERSION
    # ================================================================

    def _radians_to_servo(self, joint: JointStateInternal, radians: float) -> float:
        """
        Convert URDF joint angle (radians) to servo angle (degrees).

        Linearly maps the URDF joint range to 0-180° servo range.
        """
        # Clamp to URDF limits
        radians = max(joint.urdf_min, min(joint.urdf_max, radians))

        # Linear mapping: URDF range → servo range
        urdf_range = joint.urdf_max - joint.urdf_min
        if abs(urdf_range) < 0.001:
            return 90.0

        normalized = (radians - joint.urdf_min) / urdf_range
        servo_angle = normalized * (joint.max_limit - joint.min_limit) + joint.min_limit

        # Apply mechanical offset
        servo_angle += joint.offset

        # Final safety clamp
        return max(joint.min_limit, min(joint.max_limit, servo_angle))

    # ================================================================
    # CALLBACKS AND CONTROL LOOP
    # ================================================================

    def _joint_state_callback(self, msg: JointState):
        """Receive joint states from MoveIt/ROS and update targets."""
        if len(msg.name) != len(msg.position):
            self.get_logger().warn(
                'JointState name/position mismatch',
                throttle_duration_sec=5.0
            )
            return

        current_time = time.time()

        for i, name in enumerate(msg.name):
            if name in self.joints:
                joint = self.joints[name]
                # Convert radians to servo degrees
                target_deg = self._radians_to_servo(joint, msg.position[i])
                joint.target_angle = target_deg
                joint.last_update = current_time

    def _control_loop(self):
        """
        Main control loop - applies smoothing and drives servos.

        Called at loop_rate_hz frequency by the timer.
        """
        now = time.time()
        dt = now - self.last_loop_time
        self.last_loop_time = now

        # Clamp dt to prevent huge jumps after pause
        dt = max(0.001, min(dt, 0.1))

        for name, joint in self.joints.items():
            # Apply smoothing to get next position
            new_angle = self._apply_smoothing(joint, joint.target_angle, dt)

            # Clamp to servo limits
            new_angle = max(joint.min_limit, min(joint.max_limit, new_angle))

            # Update current angle
            old_angle = joint.current_angle
            joint.current_angle = new_angle

            # Write to hardware
            self._write_servo(joint.channel, new_angle)

            # Debug logging (throttled)
            if abs(new_angle - old_angle) > 0.1:
                self.get_logger().debug(
                    f'{name}: {old_angle:.1f}° → {new_angle:.1f}° '
                    f'(target: {joint.target_angle:.1f}°)',
                    throttle_duration_sec=0.5
                )

    def _write_servo(self, channel: int, angle: float):
        """Write angle to servo with safety checks."""
        if channel < 0 or channel > 15:
            return

        # Final safety clamp
        angle = max(self.servo_min, min(self.servo_max, angle))

        if self.hardware_ok and self.kit is not None:
            try:
                self.kit.servo[channel].angle = angle
            except Exception as e:
                self.get_logger().error(
                    f'Servo {channel} write error: {e}',
                    throttle_duration_sec=5.0
                )

    def _center_all_servos(self):
        """Move all servos to center position (90°)."""
        if self.hardware_ok and self.kit:
            for joint in self.joints.values():
                try:
                    self.kit.servo[joint.channel].angle = 90.0
                    joint.current_angle = 90.0
                    joint.target_angle = 90.0
                    joint.velocity = 0.0
                except Exception:
                    pass
            self.get_logger().info('All servos centered to 90°')

    def destroy_node(self):
        """Clean shutdown - stop timer and optionally center servos."""
        self.get_logger().info('Shutting down servo driver...')
        if hasattr(self, 'timer') and self.timer:
            self.timer.cancel()
        # Optionally center servos on shutdown:
        # self._center_all_servos()
        super().destroy_node()


def main(args=None):
    """Main entry point."""
    rclpy.init(args=args)

    node = None
    exit_code = 0

    try:
        node = ServoSmootherNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass  # Normal shutdown
    except ExternalShutdownException:
        exit_code = 1
    except Exception as e:
        print(f'Error: {e}', file=sys.stderr)
        import traceback
        traceback.print_exc()
        exit_code = 1
    finally:
        if node is not None:
            node.destroy_node()
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass

    return exit_code


if __name__ == '__main__':
    sys.exit(main())
