#!/usr/bin/env python3
"""
Robot Launch File for ServoArm

Launches the complete robot system including:
- Robot state publisher
- Servo driver node
- Arm controller node
- Optional RViz visualization

Use this launch file for running on Raspberry Pi with real hardware.

Features:
- Proper parameter type handling
- Configurable I2C settings
- Emergency stop topic support
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import (
    Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Package paths
    pkg_share = FindPackageShare("servoarm_description")

    # Launch arguments
    simulation_mode_arg = DeclareLaunchArgument(
        "simulation_mode",
        default_value="true",
        description="Run in simulation mode (no real hardware)"
    )

    i2c_bus_arg = DeclareLaunchArgument(
        "i2c_bus",
        default_value="1",
        description="I2C bus number for PCA9685"
    )

    i2c_address_arg = DeclareLaunchArgument(
        "i2c_address",
        default_value="64",
        description="I2C address for PCA9685 (decimal, 64 = 0x40)"
    )

    use_rviz_arg = DeclareLaunchArgument(
        "use_rviz",
        default_value="false",
        description="Launch RViz for visualization"
    )

    # Get URDF via xacro
    robot_description_content = Command([
        FindExecutable(name="xacro"), " ",
        PathJoinSubstitution([pkg_share, "urdf", "servoarm.urdf.xacro"]),
        " use_sim:=false",
        " use_fake_hardware:=", LaunchConfiguration("simulation_mode")
    ])

    robot_description = {"robot_description": robot_description_content}

    # Robot State Publisher
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[robot_description]
    )

    # Servo Driver Node
    servo_driver = Node(
        package="servoarm_description",
        executable="servo_driver_node.py",
        name="servo_driver",
        output="screen",
        parameters=[{
            "i2c_bus": LaunchConfiguration("i2c_bus"),
            "i2c_address": LaunchConfiguration("i2c_address"),
            "simulation_mode": LaunchConfiguration("simulation_mode"),
            "update_rate": 50.0,
            "joint_names": [
                "joint_1", "joint_2", "joint_3",
                "joint_4", "joint_5", "gripper_left_joint"
            ]
        }]
    )

    # Arm Controller Node
    arm_controller = Node(
        package="servoarm_description",
        executable="arm_controller_node.py",
        name="arm_controller",
        output="screen",
        parameters=[{
            "link_lengths": [0.05, 0.08, 0.10, 0.10, 0.05, 0.08],
            "max_velocity": 1.0,
            "trajectory_time": 2.0,
            "enable_ik_validation": True
        }]
    )

    # RViz (optional)
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=[
            "-d", PathJoinSubstitution([pkg_share, "rviz", "robot.rviz"])
        ],
        condition=IfCondition(LaunchConfiguration("use_rviz")),
        output="screen"
    )

    return LaunchDescription([
        simulation_mode_arg,
        i2c_bus_arg,
        i2c_address_arg,
        use_rviz_arg,
        robot_state_publisher,
        servo_driver,
        arm_controller,
        rviz,
    ])
