"""
Servo Hardware Interface for Raspberry Pi

Provides PCA9685 I2C servo controller support for the 6-DOF servo arm.
Compatible with MG996R, SG90, and similar PWM servos.
"""

import math
from dataclasses import dataclass, field
from typing import Optional, List, Dict
from enum import Enum


class ServoType(Enum):
    """Supported servo types with default configurations."""
    SG90 = "sg90"
    MG996R = "mg996r"
    MG90S = "mg90s"
    DS3218 = "ds3218"
    CUSTOM = "custom"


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

    # Calibration offsets
    offset_rad: float = 0.0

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
        min_pulse, max_pulse = pulse_ranges[servo_type]
        return cls(
            channel=channel,
            min_pulse_us=min_pulse,
            max_pulse_us=max_pulse,
            min_angle_rad=min_angle,
            max_angle_rad=max_angle,
            servo_type=servo_type,
        )

    def angle_to_pulse(self, angle_rad: float) -> int:
        """Convert angle in radians to pulse width in microseconds."""
        # Apply offset and inversion
        adjusted_angle = angle_rad + self.offset_rad
        if self.inverted:
            adjusted_angle = -adjusted_angle

        # Clamp to limits
        clamped = max(self.min_angle_rad, min(self.max_angle_rad, adjusted_angle))

        # Linear interpolation
        ratio = (clamped - self.min_angle_rad) / (self.max_angle_rad - self.min_angle_rad)
        pulse = self.min_pulse_us + ratio * (self.max_pulse_us - self.min_pulse_us)

        return int(pulse)

    def pulse_to_angle(self, pulse_us: int) -> float:
        """Convert pulse width in microseconds to angle in radians."""
        ratio = (pulse_us - self.min_pulse_us) / (self.max_pulse_us - self.min_pulse_us)
        angle = self.min_angle_rad + ratio * (self.max_angle_rad - self.min_angle_rad)

        if self.inverted:
            angle = -angle
        angle -= self.offset_rad

        return angle


class PCA9685Controller:
    """
    PCA9685 16-channel PWM controller for Raspberry Pi.

    Uses I2C communication to control up to 16 servo motors.
    Default I2C address is 0x40.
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

    # Constants
    CLOCK_FREQ = 25000000  # 25MHz internal oscillator

    def __init__(self, i2c_bus: int = 1, address: int = 0x40, frequency: int = 50):
        """
        Initialize PCA9685 controller.

        Args:
            i2c_bus: I2C bus number (usually 1 on Raspberry Pi)
            address: I2C address (default 0x40)
            frequency: PWM frequency in Hz (default 50Hz for servos)
        """
        self.address = address
        self.frequency = frequency
        self._bus = None
        self._i2c_bus_num = i2c_bus
        self._initialized = False

    def initialize(self) -> bool:
        """Initialize the PCA9685 controller."""
        try:
            import smbus2
            self._bus = smbus2.SMBus(self._i2c_bus_num)

            # Reset
            self._write_byte(self.MODE1, self.RESTART)
            import time
            time.sleep(0.005)

            # Set sleep mode to configure prescaler
            self._write_byte(self.MODE1, self.SLEEP)

            # Set prescaler for desired frequency
            prescale = int(round(self.CLOCK_FREQ / (4096 * self.frequency)) - 1)
            self._write_byte(self.PRESCALE, prescale)

            # Wake up and enable auto-increment
            self._write_byte(self.MODE1, self.ALLCALL)
            time.sleep(0.005)

            # Set MODE2 for totem-pole outputs
            self._write_byte(self.MODE2, self.OUTDRV)

            self._initialized = True
            return True

        except ImportError:
            print("Warning: smbus2 not available. Running in simulation mode.")
            self._initialized = True
            return True
        except Exception as e:
            print(f"Error initializing PCA9685: {e}")
            return False

    def _write_byte(self, register: int, value: int):
        """Write a byte to a register."""
        if self._bus is not None:
            self._bus.write_byte_data(self.address, register, value)

    def _read_byte(self, register: int) -> int:
        """Read a byte from a register."""
        if self._bus is not None:
            return self._bus.read_byte_data(self.address, register)
        return 0

    def set_pwm(self, channel: int, on: int, off: int):
        """
        Set PWM for a channel.

        Args:
            channel: Channel number (0-15)
            on: Tick count for rising edge (0-4095)
            off: Tick count for falling edge (0-4095)
        """
        if not 0 <= channel <= 15:
            raise ValueError(f"Channel must be 0-15, got {channel}")

        base = self.LED0_ON_L + 4 * channel

        if self._bus is not None:
            self._bus.write_byte_data(self.address, base, on & 0xFF)
            self._bus.write_byte_data(self.address, base + 1, on >> 8)
            self._bus.write_byte_data(self.address, base + 2, off & 0xFF)
            self._bus.write_byte_data(self.address, base + 3, off >> 8)

    def set_pulse_width(self, channel: int, pulse_us: int):
        """
        Set servo pulse width in microseconds.

        Args:
            channel: Channel number (0-15)
            pulse_us: Pulse width in microseconds (typically 500-2500)
        """
        # Convert pulse width to PWM ticks
        # At 50Hz, period is 20ms = 20000us
        period_us = 1000000 / self.frequency
        duty = pulse_us / period_us
        ticks = int(duty * 4096)

        self.set_pwm(channel, 0, min(ticks, 4095))

    def set_servo_angle(self, channel: int, config: ServoConfig, angle_rad: float):
        """
        Set servo to a specific angle.

        Args:
            channel: Channel number (0-15)
            config: ServoConfig for this servo
            angle_rad: Target angle in radians
        """
        pulse = config.angle_to_pulse(angle_rad)
        self.set_pulse_width(channel, pulse)

    def disable_channel(self, channel: int):
        """Disable PWM output for a channel."""
        self.set_pwm(channel, 0, 0)

    def disable_all(self):
        """Disable all PWM outputs."""
        if self._bus is not None:
            self._write_byte(self.ALL_LED_ON_L, 0)
            self._write_byte(self.ALL_LED_ON_H, 0)
            self._write_byte(self.ALL_LED_OFF_L, 0)
            self._write_byte(self.ALL_LED_OFF_H, 0)

    def close(self):
        """Close the I2C connection."""
        if self._bus is not None:
            self.disable_all()
            self._bus.close()
            self._bus = None
            self._initialized = False


@dataclass
class JointState:
    """State of a single joint."""
    position: float = 0.0
    velocity: float = 0.0
    effort: float = 0.0


class ServoArmHardware:
    """
    Hardware interface for the 6-DOF servo arm.

    Manages communication with the PCA9685 controller and provides
    position control for all arm joints.
    """

    # Default servo configurations for 6-DOF arm + gripper
    DEFAULT_CONFIGS = {
        "joint_1": ServoConfig(channel=0, min_angle_rad=-2.617, max_angle_rad=2.617),
        "joint_2": ServoConfig(channel=1, min_angle_rad=-1.57, max_angle_rad=1.57),
        "joint_3": ServoConfig(channel=2, min_angle_rad=-2.356, max_angle_rad=2.356),
        "joint_4": ServoConfig(channel=3, min_angle_rad=-1.57, max_angle_rad=1.57),
        "joint_5": ServoConfig(channel=4, min_angle_rad=-3.14, max_angle_rad=3.14),
        "gripper_left_joint": ServoConfig(channel=5, min_angle_rad=-0.02, max_angle_rad=0.0,
                                          min_pulse_us=1000, max_pulse_us=2000),
    }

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
        self.configs = configs if configs else self.DEFAULT_CONFIGS.copy()
        self.joint_states: Dict[str, JointState] = {
            name: JointState() for name in self.configs
        }
        self._command_positions: Dict[str, float] = {
            name: 0.0 for name in self.configs
        }
        self._initialized = False

    def initialize(self) -> bool:
        """Initialize the hardware interface."""
        if self.controller.initialize():
            # Move all servos to default positions
            for name, config in self.configs.items():
                self._command_positions[name] = config.default_angle_rad
                self.controller.set_servo_angle(config.channel, config, config.default_angle_rad)
                self.joint_states[name].position = config.default_angle_rad
            self._initialized = True
            return True
        return False

    def read(self) -> Dict[str, JointState]:
        """Read current joint states."""
        # For servo motors without feedback, we assume position equals command
        for name in self.joint_states:
            self.joint_states[name].position = self._command_positions[name]
            self.joint_states[name].velocity = 0.0  # No velocity feedback
        return self.joint_states

    def write(self, commands: Dict[str, float]):
        """
        Write position commands to joints.

        Args:
            commands: Dictionary mapping joint names to target positions (radians)
        """
        for name, position in commands.items():
            if name in self.configs:
                config = self.configs[name]
                # Clamp to joint limits
                clamped = max(config.min_angle_rad,
                             min(config.max_angle_rad, position))
                self._command_positions[name] = clamped
                self.controller.set_servo_angle(config.channel, config, clamped)

    def get_joint_names(self) -> List[str]:
        """Get list of joint names."""
        return list(self.configs.keys())

    def shutdown(self):
        """Shutdown the hardware interface."""
        if self._initialized:
            self.controller.close()
            self._initialized = False


# Calibration utilities
def calibrate_servo(controller: PCA9685Controller, channel: int,
                    config: ServoConfig) -> ServoConfig:
    """
    Interactive servo calibration utility.

    Guides through finding min/max pulse widths for a servo.
    Returns updated ServoConfig with calibrated values.
    """
    print(f"\nCalibrating servo on channel {channel}")
    print("=" * 40)

    # Find minimum position
    print("\nFinding minimum position...")
    print("Press Enter when servo reaches minimum without buzzing")

    min_pulse = config.min_pulse_us
    while True:
        controller.set_pulse_width(channel, min_pulse)
        response = input(f"Current pulse: {min_pulse}us. [+/-/Enter]: ").strip()
        if response == "+":
            min_pulse += 10
        elif response == "-":
            min_pulse -= 10
        elif response == "":
            break

    # Find maximum position
    print("\nFinding maximum position...")
    print("Press Enter when servo reaches maximum without buzzing")

    max_pulse = config.max_pulse_us
    while True:
        controller.set_pulse_width(channel, max_pulse)
        response = input(f"Current pulse: {max_pulse}us. [+/-/Enter]: ").strip()
        if response == "+":
            max_pulse += 10
        elif response == "-":
            max_pulse -= 10
        elif response == "":
            break

    # Return updated config
    return ServoConfig(
        channel=config.channel,
        min_pulse_us=min_pulse,
        max_pulse_us=max_pulse,
        min_angle_rad=config.min_angle_rad,
        max_angle_rad=config.max_angle_rad,
        servo_type=config.servo_type,
    )
