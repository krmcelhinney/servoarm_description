"""
ServoArm Description Package

ROS 2 Jazzy 6-DOF Servo Arm for Raspberry Pi with MoveIt 2 support.
Designed for PCA9685 I2C servo controller with MG996R/SG90 servos.

Features:
- Thread-safe hardware interface
- Comprehensive error handling
- Simulation mode fallback
- Emergency stop support
"""

__version__ = "2.0.0"
__author__ = "Robot Developer"

# Safe imports with fallback
try:
    from .servo_hardware import (
        ServoConfig,
        ServoType,
        PCA9685Controller,
        ServoArmHardware,
        JointState,
        ServoError,
        I2CError,
        CalibrationError,
        SafetyLimitError,
        create_default_configs,
        calibrate_servo_interactive,
    )
    HARDWARE_MODULE_AVAILABLE = True
except ImportError as e:
    import logging
    logging.warning(f"Failed to import servo_hardware module: {e}")
    HARDWARE_MODULE_AVAILABLE = False

    # Define placeholder classes for type hints
    class ServoConfig:
        pass

    class ServoType:
        pass

    class PCA9685Controller:
        pass

    class ServoArmHardware:
        pass

    class JointState:
        pass

    class ServoError(Exception):
        pass

    class I2CError(Exception):
        pass

    class CalibrationError(Exception):
        pass

    class SafetyLimitError(Exception):
        pass

    def create_default_configs():
        return {}

    def calibrate_servo_interactive(*args, **kwargs):
        return None

__all__ = [
    "ServoConfig",
    "ServoType",
    "PCA9685Controller",
    "ServoArmHardware",
    "JointState",
    "ServoError",
    "I2CError",
    "CalibrationError",
    "SafetyLimitError",
    "create_default_configs",
    "calibrate_servo_interactive",
    "HARDWARE_MODULE_AVAILABLE",
    "__version__",
    "__author__",
]
