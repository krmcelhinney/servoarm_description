#!/usr/bin/env python3
"""
MoveIt 2 Launch File for ServoArm

Launches MoveIt 2 move_group with:
- Robot state publisher
- OMPL planning pipeline
- RViz with MoveIt plugin

Compatible with ROS 2 Jazzy.

Features:
- Proper error handling for file loading
- Configurable planning parameters
"""

import os
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import (
    Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory


def load_yaml(package_name: str, file_path: str) -> dict:
    """Load a YAML file from a package with error handling."""
    try:
        package_path = get_package_share_directory(package_name)
        absolute_file_path = os.path.join(package_path, file_path)

        if not os.path.exists(absolute_file_path):
            print(f"Warning: YAML file not found: {absolute_file_path}")
            return {}

        with open(absolute_file_path, "r") as file:
            content = yaml.safe_load(file)
            return content if content else {}
    except Exception as e:
        print(f"Error loading YAML file {file_path}: {e}")
        return {}


def load_file(package_name: str, file_path: str) -> str:
    """Load a file as string from a package."""
    try:
        package_path = get_package_share_directory(package_name)
        absolute_file_path = os.path.join(package_path, file_path)

        with open(absolute_file_path, "r") as file:
            return file.read()
    except Exception as e:
        print(f"Error loading file {file_path}: {e}")
        return ""


def generate_launch_description():
    # Package paths
    pkg_share = FindPackageShare("servoarm_description")
    pkg_path = get_package_share_directory("servoarm_description")

    # Launch arguments
    use_sim_arg = DeclareLaunchArgument(
        "use_sim",
        default_value="false",
        description="Use simulation time"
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
        " use_fake_hardware:=true"
    ])

    robot_description = {"robot_description": robot_description_content}

    # Load SRDF with error handling
    srdf_content = load_file("servoarm_description", "config/servoarm.srdf")
    robot_description_semantic = {"robot_description_semantic": srdf_content}

    # Load configurations
    kinematics_yaml = load_yaml("servoarm_description", "config/moveit/kinematics.yaml")
    joint_limits_yaml = load_yaml("servoarm_description", "config/moveit/joint_limits.yaml")
    ompl_planning_yaml = load_yaml("servoarm_description", "config/moveit/ompl_planning.yaml")
    controllers_yaml = load_yaml("servoarm_description", "config/moveit/controllers.yaml")

    # Planning configuration
    planning_pipelines_config = {
        "planning_pipelines": ["ompl"],
        "default_planning_pipeline": "ompl",
        "ompl": ompl_planning_yaml.get("ompl", {})
    }

    # Move Group configuration
    move_group_params = {
        "publish_robot_description": True,
        "publish_robot_description_semantic": True,
        "allow_trajectory_execution": True,
        "publish_planning_scene": True,
        "publish_geometry_updates": True,
        "publish_state_updates": True,
        "publish_transforms_updates": True,
        "moveit_manage_controllers": True,
    }

    move_group_params.update(robot_description)
    move_group_params.update(robot_description_semantic)
    move_group_params.update(kinematics_yaml)
    move_group_params.update({"robot_description_planning": joint_limits_yaml})
    move_group_params.update(planning_pipelines_config)
    move_group_params.update(controllers_yaml)

    # Robot State Publisher
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[robot_description]
    )

    # Move Group Node
    move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        name="move_group",
        output="screen",
        parameters=[move_group_params],
    )

    # Joint State Publisher (for fake hardware)
    joint_state_publisher = Node(
        package="joint_state_publisher_gui",
        executable="joint_state_publisher_gui",
        name="joint_state_publisher_gui",
        output="screen"
    )

    # RViz with MoveIt config
    rviz_config_file = PathJoinSubstitution([pkg_share, "rviz", "moveit.rviz"])
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", rviz_config_file],
        parameters=[
            robot_description,
            robot_description_semantic,
            kinematics_yaml,
        ],
        condition=IfCondition(LaunchConfiguration("use_rviz")),
        output="screen"
    )

    return LaunchDescription([
        use_sim_arg,
        use_rviz_arg,
        robot_state_publisher,
        joint_state_publisher,
        move_group,
        rviz,
    ])
