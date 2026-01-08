#!/usr/bin/env python3
"""
MoveIt 2 Launch File for 6DOF Servo Arm (ROS 2 Jazzy)

CRITICAL: This launch file uses the correct MoveIt 2 Jazzy parameter structure:
- planning_pipelines MUST be a list ['ompl']
- OMPL config loaded under 'ompl' namespace
- YAML files loaded with proper structure

Usage:
    ros2 launch servoarm_description moveit.launch.py
    ros2 launch servoarm_description moveit.launch.py use_hardware:=true
"""

import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def load_yaml(package_name: str, file_path: str) -> dict:
    """Load a YAML file from a package share directory."""
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)
    try:
        with open(absolute_file_path, 'r') as file:
            return yaml.safe_load(file) or {}
    except Exception as e:
        print(f"[ERROR] Failed to load {absolute_file_path}: {e}")
        return {}


def generate_launch_description():
    """Generate launch description for MoveIt 2."""

    pkg_share = get_package_share_directory('servoarm_description')

    # File paths
    urdf_file = os.path.join(pkg_share, 'urdf', 'arm.urdf')
    srdf_file = os.path.join(pkg_share, 'config', 'moveit', 'servoarm.srdf')
    rviz_config = os.path.join(pkg_share, 'rviz', 'moveit.rviz')

    # Load URDF as string
    with open(urdf_file, 'r') as f:
        robot_description_content = f.read()

    # Load SRDF as string
    with open(srdf_file, 'r') as f:
        robot_description_semantic_content = f.read()

    # Load YAML configurations
    kinematics_yaml = load_yaml('servoarm_description', 'config/moveit/kinematics.yaml')
    joint_limits_yaml = load_yaml('servoarm_description', 'config/moveit/joint_limits.yaml')
    ompl_planning_yaml = load_yaml('servoarm_description', 'config/moveit/ompl_planning.yaml')

    # =========================================================================
    # MoveIt 2 Jazzy Parameter Structure (CRITICAL)
    # =========================================================================

    # Robot description
    robot_description = {'robot_description': robot_description_content}
    robot_description_semantic = {'robot_description_semantic': robot_description_semantic_content}

    # Kinematics configuration (under robot_description_kinematics namespace)
    robot_description_kinematics = {'robot_description_kinematics': kinematics_yaml}

    # Joint limits (under robot_description_planning namespace)
    robot_description_planning = {'robot_description_planning': joint_limits_yaml}

    # OMPL Planning Pipeline - THIS IS THE CRITICAL PART
    # MoveIt 2 expects planning_pipelines as a list AND the pipeline config under its name
    ompl_planning_pipeline_config = {
        # MUST be a list - MoveIt 2 iterates over this
        'planning_pipelines': ['ompl'],
        'default_planning_pipeline': 'ompl',
        # The OMPL config goes under the 'ompl' key
        'ompl': ompl_planning_yaml,
    }

    # Planning scene monitor options
    planning_scene_monitor_params = {
        'publish_planning_scene': True,
        'publish_geometry_updates': True,
        'publish_state_updates': True,
        'publish_transforms_updates': True,
        'publish_robot_description': True,
        'publish_robot_description_semantic': True,
    }

    # Trajectory execution (disabled for now - no controller)
    trajectory_execution_params = {
        'moveit_manage_controllers': False,
        'trajectory_execution.allowed_execution_duration_scaling': 1.2,
        'trajectory_execution.allowed_goal_duration_margin': 0.5,
        'trajectory_execution.allowed_start_tolerance': 0.01,
        'trajectory_execution.execution_duration_monitoring': False,
    }

    # Move group capabilities
    move_group_capabilities = {
        'capabilities': 'move_group/MoveGroupCartesianPathService move_group/MoveGroupExecuteTrajectoryAction move_group/MoveGroupKinematicsService move_group/MoveGroupMoveAction move_group/MoveGroupPickPlaceAction move_group/MoveGroupPlanService move_group/MoveGroupQueryPlannersService move_group/MoveGroupStateValidationService move_group/MoveGroupGetPlanningSceneService',
    }

    # =========================================================================
    # Launch Arguments
    # =========================================================================

    declared_arguments = [
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation time'
        ),
        DeclareLaunchArgument(
            'use_rviz',
            default_value='true',
            description='Start RViz2 with MoveIt plugin'
        ),
        DeclareLaunchArgument(
            'use_hardware',
            default_value='false',
            description='Start servo driver for hardware control'
        ),
    ]

    use_sim_time = LaunchConfiguration('use_sim_time')
    use_rviz = LaunchConfiguration('use_rviz')
    use_hardware = LaunchConfiguration('use_hardware')

    # =========================================================================
    # Nodes
    # =========================================================================

    # Robot State Publisher
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[
            robot_description,
            {'use_sim_time': use_sim_time}
        ]
    )

    # Joint State Publisher (provides /joint_states)
    joint_state_publisher_node = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        output='screen',
        parameters=[
            robot_description,
            {'use_sim_time': use_sim_time},
        ]
    )

    # Move Group Node - the core of MoveIt 2
    # Parameters are passed as a list of dicts
    move_group_node = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        name='move_group',
        output='screen',
        parameters=[
            robot_description,
            robot_description_semantic,
            robot_description_kinematics,
            robot_description_planning,
            ompl_planning_pipeline_config,
            planning_scene_monitor_params,
            trajectory_execution_params,
            move_group_capabilities,
            {'use_sim_time': use_sim_time},
        ],
    )

    # RViz2 with MoveIt plugin
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[
            robot_description,
            robot_description_semantic,
            robot_description_kinematics,
            {'use_sim_time': use_sim_time},
        ],
        condition=IfCondition(use_rviz)
    )

    # Servo Driver Node (optional)
    servo_driver_node = Node(
        package='servoarm_description',
        executable='servo_driver',
        name='servo_driver',
        output='screen',
        parameters=[
            {
                'max_step_degrees': 0.5,
                'loop_rate_hz': 50.0,
                'smoothing_algorithm': 'smootherstep',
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
