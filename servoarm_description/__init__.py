"""
ServoArm Description Package

ROS 2 Jazzy 6-DOF Servo Arm for Raspberry Pi with MoveIt 2 support.
Designed for PCA9685 I2C servo controller with MG996R/SG90 servos.
"""

__version__ = "2.0.0"
__author__ = "Robot Developer"

from .servo_hardware import ServoConfig, PCA9685Controller, ServoArmHardware

__all__ = [
    "ServoConfig",
    "PCA9685Controller",
    "ServoArmHardware",
]
