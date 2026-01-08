#!/usr/bin/env python3
"""
MoveIt 2 Launch File for 6DOF Servo Arm (ROS 2 Jazzy)

SIMPLIFIED: All MoveIt parameters loaded from single YAML file.
This is the cleanest, most stable approach for Jazzy.
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    pkg_share = get_package_share_directory('servoarm_description')

    # File paths
    urdf_file = os.path.join(pkg_share, 'urdf', 'arm.urdf')
    srdf_file = os.path.join(pkg_share, 'config', 'moveit', 'servoarm.srdf')
    moveit_config_file = os.path.join(pkg_share, 'config', 'moveit_config.yaml')
    rviz_config = os.path.join(pkg_share, 'rviz', 'moveit.rviz')

    # Load URDF as string
    with open(urdf_file, 'r') as f:
        robot_description = f.read()

    # Load SRDF as string
    with open(srdf_file, 'r') as f:
        robot_description_semantic = f.read()

    # Launch arguments
    declared_arguments = [
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('use_hardware', default_value='false'),
    ]

    use_sim_time = LaunchConfiguration('use_sim_time')
    use_rviz = LaunchConfiguration('use_rviz')
    use_hardware = LaunchConfiguration('use_hardware')

    # Robot State Publisher
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[
            {'robot_description': robot_description},
            {'use_sim_time': use_sim_time}
        ]
    )

    # Joint State Publisher
    joint_state_publisher_node = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        output='screen',
        parameters=[
            {'robot_description': robot_description},
            {'use_sim_time': use_sim_time},
        ]
    )

    # Move Group Node - load ALL config from YAML file
    move_group_node = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        parameters=[
            {'robot_description': robot_description},
            {'robot_description_semantic': robot_description_semantic},
            moveit_config_file,
            {'use_sim_time': use_sim_time},
        ],
    )

    # RViz2 - also needs kinematics from YAML for IK
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[
            {'robot_description': robot_description},
            {'robot_description_semantic': robot_description_semantic},
            moveit_config_file,
            {'use_sim_time': use_sim_time},
        ],
        condition=IfCondition(use_rviz)
    )

    # Servo Driver (optional hardware)
    servo_driver_node = Node(
        package='servoarm_description',
        executable='servo_driver',
        output='screen',
        parameters=[
            {
                'max_step_degrees': 0.5,
                'loop_rate_hz': 50.0,
                'smoothing_algorithm': 'smoothstep',
                'smoothing_factor': 0.15,
                'i2c_address': 64,
                'joint1_channel': 0,
                'joint2_channel': 1,
                'joint3_channel': 2,
                'joint4_channel': 3,
                'joint5_channel': 4,
                'joint6_channel': 5,
            },
            {'use_sim_time': use_sim_time},
        ],
        condition=IfCondition(use_hardware)
    )

    return LaunchDescription(
        declared_arguments + [
            robot_state_publisher_node,
            joint_state_publisher_node,
            move_group_node,
            rviz_node,
            servo_driver_node,
        ]
    )
