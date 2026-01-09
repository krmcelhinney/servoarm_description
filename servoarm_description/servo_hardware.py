"""
Servo Hardware Interface for Raspberry Pi

Provides PCA9685 I2C servo controller support for the 6-DOF servo arm.
Compatible with MG996R, SG90, and similar PWM servos.

Features:
- Safe division handling
- Comprehensive error handling
- Thread-safe operations
- Graceful degradation
"""

import math
import time
import threading
import logging
from dataclasses import dataclass
from typing import Optional, List, Dict, Tuple
from enum import Enum

# Configure logging
logging.basicConfig(level=logging.INFO)
logger = logging.getLogger(__name__)


class ServoType(Enum):
    """Supported servo types with default configurations."""
    SG90 = "sg90"
    MG996R = "mg996r"
    MG90S = "mg90s"
    DS3218 = "ds3218"
    CUSTOM = "custom"


class ServoError(Exception):
    """Base exception for servo-related errors."""
    pass


class I2CError(ServoError):
    """I2C communication error."""
    pass


class CalibrationError(ServoError):
    """Servo calibration error."""
    pass


class SafetyLimitError(ServoError):
    """Joint limit exceeded error."""
    pass


@dataclass
class ServoConfig:
    """Configuration for a single servo motor."""
    channel: int
    min_pulse_us: int = 500
    max_pulse_us: int = 2500
    min_angle_rad: float = -math.pi / 2
    max_angle_rad: float = math.pi / 2
    default_angle_rad: float = 0.0
    inverted: bool = False
    servo_type: ServoType = ServoType.MG996R
    offset_rad: float = 0.0

    def __post_init__(self):
        """Validate configuration after initialization."""
        if not 0 <= self.channel <= 15:
            raise ValueError(f"Channel must be 0-15, got {self.channel}")
        if self.min_pulse_us >= self.max_pulse_us:
            raise ValueError(
                f"min_pulse_us ({self.min_pulse_us}) must be < max_pulse_us ({self.max_pulse_us})"
            )
        if self.min_angle_rad >= self.max_angle_rad:
            raise ValueError(
                f"min_angle_rad ({self.min_angle_rad}) must be < max_angle_rad ({self.max_angle_rad})"
            )
        # Ensure default is within bounds
        self.default_angle_rad = max(
            self.min_angle_rad,
            min(self.max_angle_rad, self.default_angle_rad)
        )

    @classmethod
    def from_type(cls, channel: int, servo_type: ServoType,
                  min_angle: float = -math.pi/2,
                  max_angle: float = math.pi/2) -> "ServoConfig":
        """Create config from predefined servo type."""
        pulse_ranges = {
            ServoType.SG90: (500, 2400),
            ServoType.MG996R: (500, 2500),
            ServoType.MG90S: (500, 2400),
            ServoType.DS3218: (500, 2500),
            ServoType.CUSTOM: (500, 2500),
        }
        min_pulse, max_pulse = pulse_ranges.get(servo_type, (500, 2500))
        return cls(
            channel=channel,
            min_pulse_us=min_pulse,
            max_pulse_us=max_pulse,
            min_angle_rad=min_angle,
            max_angle_rad=max_angle,
            servo_type=servo_type,
        )

    def angle_to_pulse(self, angle_rad: float) -> int:
        """
        Convert angle in radians to pulse width in microseconds.

        Safe division handling included.
        """
        # Apply offset and inversion
        adjusted_angle = angle_rad + self.offset_rad
        if self.inverted:
            adjusted_angle = -adjusted_angle

        # Clamp to limits
        clamped = max(self.min_angle_rad, min(self.max_angle_rad, adjusted_angle))

        # Safe division with zero check
        angle_range = self.max_angle_rad - self.min_angle_rad
        if abs(angle_range) < 1e-10:
            logger.warning("Angle range is zero, using min pulse")
            return self.min_pulse_us

        # Linear interpolation
        ratio = (clamped - self.min_angle_rad) / angle_range
        pulse_range = self.max_pulse_us - self.min_pulse_us
        pulse = self.min_pulse_us + ratio * pulse_range

        return int(max(self.min_pulse_us, min(self.max_pulse_us, pulse)))

    def pulse_to_angle(self, pulse_us: int) -> float:
        """
        Convert pulse width in microseconds to angle in radians.

        Safe division handling included.
        """
        # Clamp pulse to valid range
        pulse_clamped = max(self.min_pulse_us, min(self.max_pulse_us, pulse_us))

        # Safe division
        pulse_range = self.max_pulse_us - self.min_pulse_us
        if abs(pulse_range) < 1e-10:
            logger.warning("Pulse range is zero, returning min angle")
            return self.min_angle_rad

        ratio = (pulse_clamped - self.min_pulse_us) / pulse_range
        angle_range = self.max_angle_rad - self.min_angle_rad
        angle = self.min_angle_rad + ratio * angle_range

        if self.inverted:
            angle = -angle
        angle -= self.offset_rad

        return angle

    def is_angle_safe(self, angle_rad: float) -> bool:
        """Check if angle is within safe limits."""
        adjusted = angle_rad + self.offset_rad
        if self.inverted:
            adjusted = -adjusted
        return self.min_angle_rad <= adjusted <= self.max_angle_rad


class PCA9685Controller:
    """
    PCA9685 16-channel PWM controller for Raspberry Pi.

    Thread-safe I2C communication with comprehensive error handling.
    """

    # PCA9685 Registers
    MODE1 = 0x00
    MODE2 = 0x01
    PRESCALE = 0xFE
    LED0_ON_L = 0x06
    LED0_ON_H = 0x07
    LED0_OFF_L = 0x08
    LED0_OFF_H = 0x09
    ALL_LED_ON_L = 0xFA
    ALL_LED_ON_H = 0xFB
    ALL_LED_OFF_L = 0xFC
    ALL_LED_OFF_H = 0xFD

    # Mode bits
    RESTART = 0x80
    SLEEP = 0x10
    ALLCALL = 0x01
    OUTDRV = 0x04
    INVRT = 0x10

    # Constants
    CLOCK_FREQ = 25000000  # 25MHz internal oscillator
    MIN_PRESCALE = 3
    MAX_PRESCALE = 255

    def __init__(self, i2c_bus: int = 1, address: int = 0x40, frequency: int = 50):
        """
        Initialize PCA9685 controller.

        Args:
            i2c_bus: I2C bus number (usually 1 on Raspberry Pi)
            address: I2C address (default 0x40)
            frequency: PWM frequency in Hz (default 50Hz for servos)
        """
        if not 0x00 <= address <= 0x7F:
            raise ValueError(f"Invalid I2C address: {address}")
        if not 24 <= frequency <= 1526:
            raise ValueError(f"Frequency must be 24-1526 Hz, got {frequency}")

        self.address = address
        self.frequency = frequency
        self._bus = None
        self._i2c_bus_num = i2c_bus
        self._initialized = False
        self._simulation_mode = False
        self._lock = threading.RLock()

        # Track last commanded values for each channel
        self._last_pulse: Dict[int, int] = {}

    def initialize(self) -> bool:
        """
        Initialize the PCA9685 controller.

        Returns:
            True if initialization successful, False otherwise
        """
        with self._lock:
            try:
                import smbus2
                self._bus = smbus2.SMBus(self._i2c_bus_num)
                self._simulation_mode = False

                # Software reset
                self._write_byte(self.MODE1, self.RESTART)
                time.sleep(0.01)

                # Set sleep mode to configure prescaler
                old_mode = self._read_byte(self.MODE1)
                self._write_byte(self.MODE1, (old_mode & 0x7F) | self.SLEEP)

                # Calculate and set prescaler
                prescale = int(round(self.CLOCK_FREQ / (4096.0 * self.frequency)) - 1)
                prescale = max(self.MIN_PRESCALE, min(self.MAX_PRESCALE, prescale))
                self._write_byte(self.PRESCALE, prescale)

                # Wake up
                self._write_byte(self.MODE1, old_mode & ~self.SLEEP)
                time.sleep(0.005)

                # Enable auto-increment and restart
                self._write_byte(self.MODE1, old_mode | self.RESTART)

                # Set MODE2 for totem-pole outputs
                self._write_byte(self.MODE2, self.OUTDRV)

                self._initialized = True
                logger.info(f"PCA9685 initialized at address 0x{self.address:02X}")
                return True

            except ImportError:
                logger.warning("smbus2 not available - running in simulation mode")
                self._simulation_mode = True
                self._initialized = True
                return True
            except OSError as e:
                logger.error(f"I2C error during initialization: {e}")
                logger.info("Falling back to simulation mode")
                self._simulation_mode = True
                self._initialized = True
                return True
            except Exception as e:
                logger.error(f"Unexpected error initializing PCA9685: {e}")
                return False

    def _write_byte(self, register: int, value: int) -> None:
        """Write a byte to a register with error handling."""
        if self._bus is None:
            return
        try:
            self._bus.write_byte_data(self.address, register, value & 0xFF)
        except OSError as e:
            raise I2CError(f"Failed to write to register 0x{register:02X}: {e}")

    def _read_byte(self, register: int) -> int:
        """Read a byte from a register with error handling."""
        if self._bus is None:
            return 0
        try:
            return self._bus.read_byte_data(self.address, register)
        except OSError as e:
            raise I2CError(f"Failed to read from register 0x{register:02X}: {e}")

    def set_pwm(self, channel: int, on: int, off: int) -> None:
        """
        Set PWM for a channel.

        Args:
            channel: Channel number (0-15)
            on: Tick count for rising edge (0-4095)
            off: Tick count for falling edge (0-4095)
        """
        if not 0 <= channel <= 15:
            raise ValueError(f"Channel must be 0-15, got {channel}")

        on = max(0, min(4095, on))
        off = max(0, min(4095, off))

        with self._lock:
            if self._simulation_mode or self._bus is None:
                return

            base = self.LED0_ON_L + 4 * channel
            try:
                self._bus.write_byte_data(self.address, base, on & 0xFF)
                self._bus.write_byte_data(self.address, base + 1, on >> 8)
                self._bus.write_byte_data(self.address, base + 2, off & 0xFF)
                self._bus.write_byte_data(self.address, base + 3, off >> 8)
            except OSError as e:
                logger.error(f"Failed to set PWM on channel {channel}: {e}")

    def set_pulse_width(self, channel: int, pulse_us: int) -> None:
        """
        Set servo pulse width in microseconds.

        Args:
            channel: Channel number (0-15)
            pulse_us: Pulse width in microseconds (typically 500-2500)
        """
        if not self._initialized:
            logger.warning("Controller not initialized, skipping set_pulse_width")
            return

        # Safe frequency check
        if self.frequency <= 0:
            logger.error("Invalid frequency, cannot set pulse width")
            return

        # Convert pulse width to PWM ticks
        period_us = 1000000.0 / self.frequency
        duty = pulse_us / period_us
        ticks = int(duty * 4096)
        ticks = max(0, min(4095, ticks))

        self.set_pwm(channel, 0, ticks)
        self._last_pulse[channel] = pulse_us

    def set_servo_angle(self, channel: int, config: ServoConfig, angle_rad: float) -> None:
        """
        Set servo to a specific angle.

        Args:
            channel: Channel number (0-15)
            config: ServoConfig for this servo
            angle_rad: Target angle in radians
        """
        if not config.is_angle_safe(angle_rad):
            logger.warning(
                f"Angle {angle_rad:.3f} rad exceeds limits "
                f"[{config.min_angle_rad:.3f}, {config.max_angle_rad:.3f}]"
            )

        pulse = config.angle_to_pulse(angle_rad)
        self.set_pulse_width(channel, pulse)

    def get_last_pulse(self, channel: int) -> Optional[int]:
        """Get last commanded pulse width for a channel."""
        return self._last_pulse.get(channel)

    def disable_channel(self, channel: int) -> None:
        """Disable PWM output for a channel."""
        if 0 <= channel <= 15:
            self.set_pwm(channel, 0, 0)
            self._last_pulse.pop(channel, None)

    def disable_all(self) -> None:
        """Disable all PWM outputs."""
        with self._lock:
            if self._bus is not None and not self._simulation_mode:
                try:
                    self._write_byte(self.ALL_LED_ON_L, 0)
                    self._write_byte(self.ALL_LED_ON_H, 0)
                    self._write_byte(self.ALL_LED_OFF_L, 0)
                    self._write_byte(self.ALL_LED_OFF_H, 0)
                except I2CError as e:
                    logger.error(f"Failed to disable all channels: {e}")
            self._last_pulse.clear()

    def close(self) -> None:
        """Close the I2C connection safely."""
        with self._lock:
            if self._bus is not None:
                try:
                    self.disable_all()
                    self._bus.close()
                except Exception as e:
                    logger.error(f"Error closing I2C bus: {e}")
                finally:
                    self._bus = None
                    self._initialized = False

    @property
    def is_initialized(self) -> bool:
        """Check if controller is initialized."""
        return self._initialized

    @property
    def is_simulation_mode(self) -> bool:
        """Check if running in simulation mode."""
        return self._simulation_mode


@dataclass
class JointState:
    """State of a single joint with timestamp."""
    position: float = 0.0
    velocity: float = 0.0
    effort: float = 0.0
    timestamp: float = 0.0

    def update(self, position: float, velocity: float = 0.0, effort: float = 0.0) -> None:
        """Update joint state with current time."""
        self.position = position
        self.velocity = velocity
        self.effort = effort
        self.timestamp = time.time()


def create_default_configs() -> Dict[str, ServoConfig]:
    """Create fresh default servo configurations."""
    return {
        "joint_1": ServoConfig(channel=0, min_angle_rad=-2.617, max_angle_rad=2.617),
        "joint_2": ServoConfig(channel=1, min_angle_rad=-1.57, max_angle_rad=1.57),
        "joint_3": ServoConfig(channel=2, min_angle_rad=-2.356, max_angle_rad=2.356),
        "joint_4": ServoConfig(channel=3, min_angle_rad=-1.57, max_angle_rad=1.57),
        "joint_5": ServoConfig(channel=4, min_angle_rad=-3.14, max_angle_rad=3.14),
        "gripper_left_joint": ServoConfig(
            channel=5, min_angle_rad=-0.02, max_angle_rad=0.0,
            min_pulse_us=1000, max_pulse_us=2000
        ),
    }


class ServoArmHardware:
    """
    Hardware interface for the 6-DOF servo arm.

    Thread-safe operation with comprehensive error handling.
    """

    def __init__(self, i2c_bus: int = 1, address: int = 0x40,
                 configs: Optional[Dict[str, ServoConfig]] = None):
        """
        Initialize the servo arm hardware.

        Args:
            i2c_bus: I2C bus number
            address: PCA9685 I2C address
            configs: Optional custom servo configurations
        """
        self.controller = PCA9685Controller(i2c_bus, address)
        self.configs = configs if configs else create_default_configs()
        self._lock = threading.RLock()

        self.joint_states: Dict[str, JointState] = {
            name: JointState() for name in self.configs
        }
        self._command_positions: Dict[str, float] = {
            name: config.default_angle_rad for name, config in self.configs.items()
        }
        self._initialized = False
        self._emergency_stop = False

    def initialize(self) -> bool:
        """Initialize the hardware interface."""
        with self._lock:
            if self.controller.initialize():
                # Move all servos to default positions safely
                for name, config in self.configs.items():
                    try:
                        default_pos = config.default_angle_rad
                        self._command_positions[name] = default_pos
                        self.controller.set_servo_angle(config.channel, config, default_pos)
                        self.joint_states[name].update(default_pos)
                        time.sleep(0.01)  # Small delay between servos
                    except Exception as e:
                        logger.error(f"Failed to initialize joint {name}: {e}")

                self._initialized = True
                self._emergency_stop = False
                logger.info("ServoArmHardware initialized successfully")
                return True
            return False

    def read(self) -> Dict[str, JointState]:
        """Read current joint states (thread-safe)."""
        with self._lock:
            for name in self.joint_states:
                self.joint_states[name].position = self._command_positions.get(name, 0.0)
                self.joint_states[name].velocity = 0.0
                self.joint_states[name].timestamp = time.time()
            return self.joint_states.copy()

    def write(self, commands: Dict[str, float]) -> bool:
        """
        Write position commands to joints (thread-safe).

        Args:
            commands: Dictionary mapping joint names to target positions (radians)

        Returns:
            True if all commands executed successfully
        """
        if self._emergency_stop:
            logger.warning("Emergency stop active, ignoring commands")
            return False

        success = True
        with self._lock:
            for name, position in commands.items():
                if name not in self.configs:
                    logger.warning(f"Unknown joint: {name}")
                    continue

                config = self.configs[name]

                # Clamp to joint limits with warning
                clamped = max(config.min_angle_rad, min(config.max_angle_rad, position))
                if abs(clamped - position) > 0.001:
                    logger.debug(
                        f"Joint {name}: position {position:.3f} clamped to {clamped:.3f}"
                    )

                try:
                    self._command_positions[name] = clamped
                    self.controller.set_servo_angle(config.channel, config, clamped)
                except Exception as e:
                    logger.error(f"Failed to write to joint {name}: {e}")
                    success = False

        return success

    def write_single(self, joint_name: str, position: float) -> bool:
        """Write position command to a single joint."""
        return self.write({joint_name: position})

    def emergency_stop(self) -> None:
        """Trigger emergency stop - disable all servos."""
        with self._lock:
            self._emergency_stop = True
            self.controller.disable_all()
            logger.warning("EMERGENCY STOP ACTIVATED")

    def release_emergency_stop(self) -> None:
        """Release emergency stop."""
        with self._lock:
            self._emergency_stop = False
            logger.info("Emergency stop released")

    def get_joint_names(self) -> List[str]:
        """Get list of joint names."""
        return list(self.configs.keys())

    def get_joint_limits(self, joint_name: str) -> Optional[Tuple[float, float]]:
        """Get joint limits for a specific joint."""
        if joint_name in self.configs:
            config = self.configs[joint_name]
            return (config.min_angle_rad, config.max_angle_rad)
        return None

    def shutdown(self) -> None:
        """Shutdown the hardware interface safely."""
        with self._lock:
            if self._initialized:
                logger.info("Shutting down ServoArmHardware")
                self.controller.close()
                self._initialized = False

    @property
    def is_initialized(self) -> bool:
        """Check if hardware is initialized."""
        return self._initialized

    @property
    def is_emergency_stopped(self) -> bool:
        """Check if emergency stop is active."""
        return self._emergency_stop


def calibrate_servo_interactive(controller: PCA9685Controller, channel: int,
                                config: ServoConfig) -> Optional[ServoConfig]:
    """
    Interactive servo calibration utility.

    Returns updated ServoConfig with calibrated values or None if cancelled.
    """
    if not controller.is_initialized:
        logger.error("Controller not initialized")
        return None

    print(f"\nCalibrating servo on channel {channel}")
    print("=" * 40)

    try:
        # Find minimum position
        print("\nFinding minimum position...")
        print("Press Enter when servo reaches minimum without buzzing")
        print("Commands: + (increase), - (decrease), q (quit), Enter (accept)")

        min_pulse = config.min_pulse_us
        while True:
            controller.set_pulse_width(channel, min_pulse)
            response = input(f"Current pulse: {min_pulse}us > ").strip().lower()
            if response == "+":
                min_pulse = min(min_pulse + 10, 3000)
            elif response == "-":
                min_pulse = max(min_pulse - 10, 100)
            elif response == "q":
                print("Calibration cancelled")
                return None
            elif response == "":
                break

        # Find maximum position
        print("\nFinding maximum position...")
        max_pulse = config.max_pulse_us
        while True:
            controller.set_pulse_width(channel, max_pulse)
            response = input(f"Current pulse: {max_pulse}us > ").strip().lower()
            if response == "+":
                max_pulse = min(max_pulse + 10, 3000)
            elif response == "-":
                max_pulse = max(max_pulse - 10, 100)
            elif response == "q":
                print("Calibration cancelled")
                return None
            elif response == "":
                break

        if min_pulse >= max_pulse:
            raise CalibrationError("min_pulse must be less than max_pulse")

        # Return updated config
        new_config = ServoConfig(
            channel=config.channel,
            min_pulse_us=min_pulse,
            max_pulse_us=max_pulse,
            min_angle_rad=config.min_angle_rad,
            max_angle_rad=config.max_angle_rad,
            servo_type=config.servo_type,
        )

        print(f"\nCalibration complete!")
        print(f"  Min pulse: {min_pulse}us")
        print(f"  Max pulse: {max_pulse}us")

        return new_config

    except KeyboardInterrupt:
        print("\nCalibration interrupted")
        return None
    except Exception as e:
        logger.error(f"Calibration error: {e}")
        return None
