#!/usr/bin/env python3
"""
Bringup Launch File for ServoArm with ROS 2 Control

Launches the complete ROS 2 Control stack:
- Robot state publisher
- Controller manager
- Joint state broadcaster
- Joint trajectory controller
- Gripper controller

Features:
- Delayed controller spawning for proper initialization
- Configurable fake/real hardware
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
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
    use_sim_arg = DeclareLaunchArgument(
        "use_sim",
        default_value="false",
        description="Use simulation"
    )

    use_fake_hardware_arg = DeclareLaunchArgument(
        "use_fake_hardware",
        default_value="true",
        description="Use fake hardware interface"
    )

    use_rviz_arg = DeclareLaunchArgument(
        "use_rviz",
        default_value="true",
        description="Launch RViz"
    )

    # Get URDF via xacro
    robot_description_content = Command([
        FindExecutable(name="xacro"), " ",
        PathJoinSubstitution([pkg_share, "urdf", "servoarm.urdf.xacro"]),
        " use_sim:=", LaunchConfiguration("use_sim"),
        " use_fake_hardware:=", LaunchConfiguration("use_fake_hardware")
    ])

    robot_description = {"robot_description": robot_description_content}

    # Controller config
    controller_config = PathJoinSubstitution([
        pkg_share, "config", "ros2_controllers.yaml"
    ])

    # Robot State Publisher
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[robot_description]
    )

    # Controller Manager
    controller_manager = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[robot_description, controller_config],
        output="screen"
    )

    # Spawner for joint state broadcaster
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager", "/controller_manager"
        ],
        output="screen"
    )

    # Spawner for arm controller (delayed)
    arm_controller_spawner = TimerAction(
        period=2.0,
        actions=[
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=[
                    "arm_controller",
                    "--controller-manager", "/controller_manager"
                ],
                output="screen"
            )
        ]
    )

    # Spawner for gripper controller (delayed)
    gripper_controller_spawner = TimerAction(
        period=3.0,
        actions=[
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=[
                    "gripper_controller",
                    "--controller-manager", "/controller_manager"
                ],
                output="screen"
            )
        ]
    )

    # RViz
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        arguments=[
            "-d", PathJoinSubstitution([pkg_share, "rviz", "robot.rviz"])
        ],
        condition=IfCondition(LaunchConfiguration("use_rviz")),
        output="screen"
    )

    return LaunchDescription([
        use_sim_arg,
        use_fake_hardware_arg,
        use_rviz_arg,
        robot_state_publisher,
        controller_manager,
        joint_state_broadcaster_spawner,
        arm_controller_spawner,
        gripper_controller_spawner,
        rviz,
    ])
