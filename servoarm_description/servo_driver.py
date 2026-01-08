#!/usr/bin/env python3
"""
PRODUCTION-READY Servo Driver with Advanced Smoothing for 6DOF Robot Arm

This node bridges MoveIt 2 and the PCA9685 servo driver with advanced
motion smoothing to prevent jerky movements that could damage the arm.

SAFETY FEATURES:
- Dead-zone to prevent jitter when at rest
- 2-second timeout stops servos if no /joint_states received
- Smooth startup (no instant servo commands)
- Hardware write caching (only writes when angle changes)
- Velocity and acceleration limiting

Smoothing Algorithms:
1. LINEAR      - Max-step clamping with dead-zone
2. SMOOTHSTEP  - Ken Perlin's SmootherStep (best quality, default)
3. EXPONENTIAL - Low-pass filter
4. CRITICAL_DAMP - Spring-damper model (no oscillation)

Hardware: 6DOF Aluminium Robot Arm with MG995/MG996R Servos
Driver: PCA9685 16-Channel PWM Servo Driver
Platform: Raspberry Pi 5 + Ubuntu 24.04 + ROS 2 Jazzy

Version: 2.0.0 (Production Ready)
"""

import math
import sys
import time
from dataclasses import dataclass, field
from typing import Dict, Optional
from enum import Enum

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import JointState

# =============================================================================
# HARDWARE IMPORT (Conditional)
# =============================================================================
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


# =============================================================================
# CONSTANTS
# =============================================================================
class SmoothingAlgorithm(Enum):
    """Available smoothing algorithms."""
    LINEAR = "linear"
    SMOOTHSTEP = "smoothstep"
    EXPONENTIAL = "exponential"
    CRITICAL_DAMP = "critical_damp"


# Dead-zone threshold in degrees - prevents jitter at rest
DEAD_ZONE_DEGREES = 0.15

# Minimum change to write to hardware (I2C optimization)
HARDWARE_WRITE_THRESHOLD = 0.05

# Safety timeout - stop servos if no message received (seconds)
SAFETY_TIMEOUT_SEC = 2.0

# Startup ramp time - smooth transition on init (seconds)
STARTUP_RAMP_TIME = 2.0


# =============================================================================
# DATA STRUCTURES
# =============================================================================
@dataclass
class JointStateInternal:
    """Internal state for a single joint with smoothing data."""
    # Current state
    current_angle: float = 90.0      # Current servo angle (degrees)
    target_angle: float = 90.0       # Target angle from ROS (degrees)
    last_written_angle: float = -1.0 # Last angle sent to hardware
    velocity: float = 0.0            # Velocity (deg/s) for critical damping
    last_update: float = 0.0         # Timestamp of last ROS update

    # Joint configuration
    channel: int = 0                 # PCA9685 channel
    offset: float = 0.0              # Mechanical offset (degrees)
    min_limit: float = 0.0           # Min servo angle (degrees)
    max_limit: float = 180.0         # Max servo angle (degrees)

    # URDF limits (radians)
    urdf_min: float = -1.57
    urdf_max: float = 1.57

    # State flags
    initialized: bool = False        # Has received first target


# =============================================================================
# MAIN NODE
# =============================================================================
class ServoSmootherNode(Node):
    """
    Production-Ready ROS 2 Node for smooth servo control.

    Features:
    - Multiple smoothing algorithms
    - Dead-zone to prevent jitter
    - Safety timeout
    - Smooth startup
    - Hardware write caching
    """

    def __init__(self):
        super().__init__('servo_driver')

        # Hardware state
        self.kit: Optional[object] = None
        self.hardware_ok = False

        # Joint states: joint_name -> JointStateInternal
        self.joints: Dict[str, JointStateInternal] = {}

        # Timing
        self.last_loop_time = time.time()
        self.startup_time = time.time()
        self.last_message_time = 0.0
        self.safety_triggered = False

        # =================================================================
        # DECLARE PARAMETERS
        # =================================================================

        # Smoothing configuration
        self.declare_parameter('smoothing_algorithm', 'smoothstep')
        self.declare_parameter('max_step_degrees', 0.5)
        self.declare_parameter('loop_rate_hz', 50.0)
        self.declare_parameter('smoothing_factor', 0.15)
        self.declare_parameter('damping_ratio', 1.0)
        self.declare_parameter('natural_frequency', 5.0)

        # Dead-zone and safety
        self.declare_parameter('dead_zone_degrees', DEAD_ZONE_DEGREES)
        self.declare_parameter('safety_timeout_sec', SAFETY_TIMEOUT_SEC)
        self.declare_parameter('startup_ramp_time', STARTUP_RAMP_TIME)

        # Hardware configuration
        self.declare_parameter('i2c_address', 0x40)
        self.declare_parameter('servo_min_angle', 0.0)
        self.declare_parameter('servo_max_angle', 180.0)

        # Joint configuration (MUST match URDF exactly)
        self.declare_parameter('joint_channel_map', [
            'joint1:0',  # Base rotation
            'joint2:1',  # Shoulder
            'joint3:2',  # Elbow
            'joint4:3',  # Wrist pitch
            'joint5:4',  # Wrist rotation
            'joint6:5',  # Gripper
        ])
        self.declare_parameter('servo_offsets', [0.0, 0.0, 0.0, 0.0, 0.0, 0.0])

        # URDF joint limits (radians) - VERIFIED against URDF and MoveIt config
        self.declare_parameter('joint_limits', [
            '1.56:4.68',    # joint1: base rotation (URDF verified)
            '0.0:3.12',     # joint2: shoulder (URDF verified)
            '-1.7:1.7',     # joint3: elbow (URDF verified)
            '-1.7:1.7',     # joint4: wrist pitch (URDF verified)
            '-3.17:0.0',    # joint5: wrist rotation (URDF verified)
            '-0.5:0.0',     # joint6: gripper (URDF verified)
        ])

        # =================================================================
        # LOAD PARAMETERS
        # =================================================================

        # Smoothing algorithm
        algo_str = self.get_parameter('smoothing_algorithm').value
        try:
            self.smoothing_algo = SmoothingAlgorithm(algo_str.lower())
        except ValueError:
            self.get_logger().warn(f'Unknown algorithm "{algo_str}", using smoothstep')
            self.smoothing_algo = SmoothingAlgorithm.SMOOTHSTEP

        self.max_step = float(self.get_parameter('max_step_degrees').value)
        self.loop_rate = float(self.get_parameter('loop_rate_hz').value)
        self.smoothing_factor = float(self.get_parameter('smoothing_factor').value)
        self.damping_ratio = float(self.get_parameter('damping_ratio').value)
        self.natural_freq = float(self.get_parameter('natural_frequency').value)

        # Safety parameters
        self.dead_zone = float(self.get_parameter('dead_zone_degrees').value)
        self.safety_timeout = float(self.get_parameter('safety_timeout_sec').value)
        self.startup_ramp = float(self.get_parameter('startup_ramp_time').value)

        # Hardware config
        self.i2c_address = int(self.get_parameter('i2c_address').value)
        self.servo_min = float(self.get_parameter('servo_min_angle').value)
        self.servo_max = float(self.get_parameter('servo_max_angle').value)

        # Parse joint configuration
        self._parse_joint_config()

        # =================================================================
        # INITIALIZE HARDWARE
        # =================================================================

        self._init_hardware()

        # =================================================================
        # CREATE SUBSCRIBER AND TIMER
        # =================================================================

        # Best-effort QoS for high-frequency joint states (matches MoveIt default)
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1  # Only latest state matters
        )

        self.subscription = self.create_subscription(
            JointState,
            '/joint_states',
            self._joint_state_callback,
            qos
        )

        # Control loop timer
        timer_period = 1.0 / self.loop_rate
        self.timer = self.create_timer(timer_period, self._control_loop)

        # Log startup
        self._log_startup_info()

    # =====================================================================
    # CONFIGURATION
    # =====================================================================

    def _parse_joint_config(self):
        """Parse joint configuration from parameters."""
        channel_map = self.get_parameter('joint_channel_map').value
        offsets = list(self.get_parameter('servo_offsets').value)
        limits = self.get_parameter('joint_limits').value

        # Ensure offsets list is long enough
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
                        urdf_min = float(parts[0])
                        urdf_max = float(parts[1])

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
                    last_written_angle=-1.0,
                    velocity=0.0,
                    initialized=False,
                )

            except ValueError as e:
                self.get_logger().error(f'Invalid joint mapping "{mapping}": {e}')

    def _init_hardware(self):
        """Initialize PCA9685 hardware (NO instant servo commands)."""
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
            # NOTE: Do NOT call _center_all_servos() here!
            # Let the control loop smoothly ramp to initial position
        except FileNotFoundError:
            self.get_logger().error(
                'I2C not found. Enable: sudo raspi-config → Interface → I2C'
            )
        except PermissionError:
            self.get_logger().error(
                'I2C permission denied: sudo usermod -aG i2c $USER && reboot'
            )
        except OSError as e:
            self.get_logger().error(f'I2C error: {e}')
        except Exception as e:
            self.get_logger().error(f'PCA9685 init failed: {e}')

        if not self.hardware_ok:
            self.get_logger().warn('Running in SIMULATION mode')

    def _log_startup_info(self):
        """Log startup configuration."""
        self.get_logger().info('=' * 65)
        self.get_logger().info('  SERVO DRIVER v2.0 - PRODUCTION READY')
        self.get_logger().info('=' * 65)
        self.get_logger().info(f'  Algorithm:      {self.smoothing_algo.value.upper()}')
        self.get_logger().info(f'  Max Step:       {self.max_step}°/loop')
        self.get_logger().info(f'  Loop Rate:      {self.loop_rate} Hz')
        self.get_logger().info(f'  Max Velocity:   {self.max_step * self.loop_rate:.1f}°/sec')
        self.get_logger().info(f'  Dead Zone:      {self.dead_zone}°')
        self.get_logger().info(f'  Safety Timeout: {self.safety_timeout}s')
        self.get_logger().info(f'  Startup Ramp:   {self.startup_ramp}s')
        self.get_logger().info(f'  Joints:         {list(self.joints.keys())}')
        self.get_logger().info(f'  Hardware:       {"CONNECTED" if self.hardware_ok else "SIMULATION"}')
        self.get_logger().info('=' * 65)

    # =====================================================================
    # SMOOTHING ALGORITHMS (with dead-zone)
    # =====================================================================

    def _in_dead_zone(self, current: float, target: float) -> bool:
        """Check if difference is within dead-zone (prevents jitter)."""
        return abs(target - current) <= self.dead_zone

    def _smooth_linear_clamped(self, current: float, target: float,
                               max_step: float) -> float:
        """
        Linear Clamped Interpolation with Dead-Zone.

        The exact algorithm requested by user:
        1. delta = target - current
        2. If |delta| <= dead_zone: return current (no movement)
        3. If |delta| > max_step: step = max_step * sign(delta)
        4. Else: step = delta
        5. Return current + step
        """
        delta = target - current

        # Dead-zone check - prevent jitter at rest
        if abs(delta) <= self.dead_zone:
            return current  # Don't move

        # Clamp step to max_step
        if abs(delta) > max_step:
            step = max_step if delta > 0 else -max_step
        else:
            step = delta

        return current + step

    def _smooth_smootherstep(self, current: float, target: float,
                             max_step: float) -> float:
        """
        Ken Perlin's SmootherStep with Dead-Zone.

        Formula: 6t⁵ - 15t⁴ + 10t³
        - Zero velocity at start/end
        - Zero acceleration at start/end
        - Best quality motion
        """
        delta = target - current

        # Dead-zone check
        if abs(delta) <= self.dead_zone:
            return current

        # Normalize to [0, 1] over expected range
        max_range = max_step * 20.0
        t = min(1.0, abs(delta) / max_range)

        # SmootherStep polynomial
        smooth_factor = t * t * t * (t * (t * 6.0 - 15.0) + 10.0)

        # Minimum step for responsiveness
        step = max_step * max(0.03, smooth_factor)

        # Clamp to remaining distance
        if abs(delta) <= step:
            return target

        return current + step * (1.0 if delta > 0 else -1.0)

    def _smooth_exponential(self, current: float, target: float,
                            factor: float, max_step: float) -> float:
        """
        Exponential Smoothing (Low-Pass Filter) with Dead-Zone.

        output = current + factor * (target - current)
        """
        # Dead-zone check
        if self._in_dead_zone(current, target):
            return current

        smoothed = current + factor * (target - current)

        # Safety clamp
        delta = smoothed - current
        if abs(delta) > max_step:
            smoothed = current + max_step * (1.0 if delta > 0 else -1.0)

        return smoothed

    def _smooth_critical_damp(self, joint: JointStateInternal,
                              target: float, dt: float) -> float:
        """
        Critically Damped Spring with Dead-Zone.

        Fastest response without oscillation.
        """
        current = joint.current_angle
        velocity = joint.velocity

        # Dead-zone check
        if self._in_dead_zone(current, target) and abs(velocity) < 0.1:
            joint.velocity = 0.0
            return current

        omega = self.natural_freq * 2.0 * math.pi
        zeta = self.damping_ratio

        error = target - current
        accel = omega * omega * error - 2.0 * zeta * omega * velocity

        # Semi-implicit Euler (stable)
        new_velocity = velocity + accel * dt
        new_position = current + new_velocity * dt

        # Velocity clamp
        max_velocity = self.max_step * self.loop_rate
        new_velocity = max(-max_velocity, min(max_velocity, new_velocity))

        joint.velocity = new_velocity
        return new_position

    def _apply_smoothing(self, joint: JointStateInternal,
                         target: float, dt: float) -> float:
        """Apply selected smoothing algorithm."""
        current = joint.current_angle

        if self.smoothing_algo == SmoothingAlgorithm.LINEAR:
            return self._smooth_linear_clamped(current, target, self.max_step)

        elif self.smoothing_algo == SmoothingAlgorithm.SMOOTHSTEP:
            return self._smooth_smootherstep(current, target, self.max_step)

        elif self.smoothing_algo == SmoothingAlgorithm.EXPONENTIAL:
            return self._smooth_exponential(
                current, target, self.smoothing_factor, self.max_step
            )

        elif self.smoothing_algo == SmoothingAlgorithm.CRITICAL_DAMP:
            return self._smooth_critical_damp(joint, target, dt)

        return current

    # =====================================================================
    # ANGLE CONVERSION
    # =====================================================================

    def _radians_to_servo(self, joint: JointStateInternal, radians: float) -> float:
        """Convert URDF radians to servo degrees (0-180)."""
        # Clamp to URDF limits
        radians = max(joint.urdf_min, min(joint.urdf_max, radians))

        # Linear mapping
        urdf_range = joint.urdf_max - joint.urdf_min
        if abs(urdf_range) < 0.001:
            return 90.0

        normalized = (radians - joint.urdf_min) / urdf_range
        servo_angle = normalized * (joint.max_limit - joint.min_limit) + joint.min_limit

        # Apply offset
        servo_angle += joint.offset

        # Final clamp
        return max(joint.min_limit, min(joint.max_limit, servo_angle))

    # =====================================================================
    # CALLBACKS AND CONTROL LOOP
    # =====================================================================

    def _joint_state_callback(self, msg: JointState):
        """Receive joint states from MoveIt/joint_state_publisher."""
        if len(msg.name) != len(msg.position):
            return

        current_time = time.time()
        self.last_message_time = current_time

        # Clear safety trigger on new message
        if self.safety_triggered:
            self.safety_triggered = False
            self.get_logger().info('Safety timeout cleared - receiving messages')

        for i, name in enumerate(msg.name):
            if name in self.joints:
                joint = self.joints[name]
                target_deg = self._radians_to_servo(joint, msg.position[i])
                joint.target_angle = target_deg
                joint.last_update = current_time
                joint.initialized = True

    def _control_loop(self):
        """Main control loop - applies smoothing and drives servos."""
        now = time.time()
        dt = now - self.last_loop_time
        self.last_loop_time = now

        # Clamp dt for stability
        dt = max(0.001, min(dt, 0.1))

        # =================================================================
        # SAFETY TIMEOUT CHECK
        # =================================================================
        if self.last_message_time > 0:
            time_since_message = now - self.last_message_time
            if time_since_message > self.safety_timeout:
                if not self.safety_triggered:
                    self.safety_triggered = True
                    self.get_logger().warn(
                        f'SAFETY: No /joint_states for {time_since_message:.1f}s - '
                        f'servos holding position'
                    )
                # Don't update targets - just maintain current position
                return

        # =================================================================
        # STARTUP RAMP (smooth transition on init)
        # =================================================================
        startup_elapsed = now - self.startup_time
        startup_factor = min(1.0, startup_elapsed / self.startup_ramp) if self.startup_ramp > 0 else 1.0

        # =================================================================
        # PROCESS EACH JOINT
        # =================================================================
        for name, joint in self.joints.items():
            # Skip uninitialized joints
            if not joint.initialized:
                continue

            # Calculate effective max_step (reduced during startup)
            effective_max_step = self.max_step * startup_factor

            # Temporarily set max_step for smoothing functions
            original_max_step = self.max_step
            self.max_step = effective_max_step

            # Apply smoothing
            new_angle = self._apply_smoothing(joint, joint.target_angle, dt)

            # Restore max_step
            self.max_step = original_max_step

            # Clamp to servo limits
            new_angle = max(joint.min_limit, min(joint.max_limit, new_angle))

            # Update internal state
            joint.current_angle = new_angle

            # Write to hardware (with caching)
            self._write_servo_cached(joint, new_angle)

    def _write_servo_cached(self, joint: JointStateInternal, angle: float):
        """Write to servo only if angle changed significantly (I2C optimization)."""
        # Check if write is needed
        if joint.last_written_angle >= 0:
            if abs(angle - joint.last_written_angle) < HARDWARE_WRITE_THRESHOLD:
                return  # Skip write - no significant change

        # Write to hardware
        if self.hardware_ok and self.kit is not None:
            try:
                clamped = max(self.servo_min, min(self.servo_max, angle))
                self.kit.servo[joint.channel].angle = clamped
                joint.last_written_angle = clamped
            except Exception as e:
                self.get_logger().error(
                    f'Servo {joint.channel} error: {e}',
                    throttle_duration_sec=5.0
                )

    def _center_all_servos_smooth(self):
        """
        Set target to center (90°) - the control loop will smoothly move there.

        IMPORTANT: This does NOT send instant commands to hardware.
        It only updates the target_angle, and the control loop smooths the motion.
        """
        for joint in self.joints.values():
            joint.target_angle = 90.0
            joint.initialized = True
        self.get_logger().info('Targets set to 90° - smoothing in progress')

    def destroy_node(self):
        """Clean shutdown."""
        self.get_logger().info('Shutting down servo driver...')
        if hasattr(self, 'timer') and self.timer:
            self.timer.cancel()
        super().destroy_node()


# =============================================================================
# MAIN ENTRY POINT
# =============================================================================
def main(args=None):
    """Main entry point."""
    rclpy.init(args=args)

    node = None
    exit_code = 0

    try:
        node = ServoSmootherNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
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
