#!/usr/bin/env python3
"""
MoveIt 2 Launch File for 6DOF Servo Arm (ROS 2 Jazzy Compatible)

This launch file starts:
1. robot_state_publisher - Publishes robot URDF and TF
2. move_group - MoveIt motion planning with OMPL
3. rviz2 - Visualization with Interactive Markers
4. servo_driver - Hardware control with smoothing (optional)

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


def load_yaml(package_name: str, file_path: str) -> dict:
    """Load a YAML file from a package share directory."""
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)
    try:
        with open(absolute_file_path, 'r') as file:
            return yaml.safe_load(file) or {}
    except Exception as e:
        print(f"[WARN] Error loading {absolute_file_path}: {e}")
        return {}


def generate_launch_description():
    """Generate launch description for MoveIt 2."""

    # Package share directory
    pkg_share = get_package_share_directory('servoarm_description')

    # File paths
    urdf_file = os.path.join(pkg_share, 'urdf', 'arm.urdf')
    srdf_file = os.path.join(pkg_share, 'config', 'moveit', 'servoarm.srdf')
    rviz_config = os.path.join(pkg_share, 'rviz', 'moveit.rviz')

    # Load URDF
    with open(urdf_file, 'r') as f:
        robot_description_content = f.read()

    # Load SRDF
    with open(srdf_file, 'r') as f:
        robot_description_semantic_content = f.read()

    # Load raw YAML configurations
    kinematics_yaml = load_yaml('servoarm_description', 'config/moveit/kinematics.yaml')
    joint_limits_yaml = load_yaml('servoarm_description', 'config/moveit/joint_limits.yaml')
    ompl_yaml = load_yaml('servoarm_description', 'config/moveit/ompl_planning.yaml')

    # =========================================================================
    # CRITICAL: MoveIt 2 Jazzy Parameter Structure
    # Parameters must be namespaced correctly for move_group to load them
    # =========================================================================

    # Robot description parameters
    robot_description = {'robot_description': robot_description_content}
    robot_description_semantic = {'robot_description_semantic': robot_description_semantic_content}

    # Kinematics - must be under 'robot_description_kinematics' namespace
    robot_description_kinematics = {'robot_description_kinematics': kinematics_yaml}

    # Joint limits - must be under 'robot_description_planning' namespace
    robot_description_planning = {
        'robot_description_planning': joint_limits_yaml
    }

    # OMPL Planning Pipeline Configuration
    # IMPORTANT: Use string concatenation, NOT tuples (parentheses cause errors)
    request_adapters_str = ' '.join([
        'default_planning_request_adapters/ResolveConstraintFrames',
        'default_planning_request_adapters/ValidateWorkspaceBounds',
        'default_planning_request_adapters/CheckStartStateBounds',
        'default_planning_request_adapters/CheckStartStateCollision',
    ])

    response_adapters_str = ' '.join([
        'default_planning_response_adapters/AddTimeOptimalParameterization',
        'default_planning_response_adapters/ValidateSolution',
        'default_planning_response_adapters/DisplayMotionPath',
    ])

    ompl_planning_pipeline_config = {
        'planning_pipelines': ['ompl'],
        'default_planning_pipeline': 'ompl',
        'ompl': {
            'planning_plugin': 'ompl_interface/OMPLPlanner',
            'request_adapters': request_adapters_str,
            'response_adapters': response_adapters_str,
            'start_state_max_bounds_error': 0.1,
        }
    }

    # Merge OMPL planner configurations into the ompl namespace
    if ompl_yaml:
        ompl_planning_pipeline_config['ompl'].update(ompl_yaml)

    # Trajectory execution parameters
    trajectory_execution = {
        'moveit_manage_controllers': False,
        'trajectory_execution.allowed_execution_duration_scaling': 1.2,
        'trajectory_execution.allowed_goal_duration_margin': 0.5,
        'trajectory_execution.allowed_start_tolerance': 0.01,
        'trajectory_execution.execution_duration_monitoring': False,
    }

    # Planning scene monitor - CRITICAL for Interactive Markers
    planning_scene_monitor_parameters = {
        'publish_planning_scene': True,
        'publish_geometry_updates': True,
        'publish_state_updates': True,
        'publish_transforms_updates': True,
        'publish_robot_description': True,
        'publish_robot_description_semantic': True,
    }

    # Move group capabilities - enable all features
    # IMPORTANT: Use string join, NOT tuple with parentheses
    capabilities_str = ' '.join([
        'move_group/MoveGroupCartesianPathService',
        'move_group/MoveGroupExecuteTrajectoryAction',
        'move_group/MoveGroupKinematicsService',
        'move_group/MoveGroupMoveAction',
        'move_group/MoveGroupPickPlaceAction',
        'move_group/MoveGroupPlanService',
        'move_group/MoveGroupQueryPlannersService',
        'move_group/MoveGroupStateValidationService',
        'move_group/MoveGroupGetPlanningSceneService',
    ])

    move_group_capabilities = {
        'capabilities': capabilities_str,
    }

    # Sensor parameters (empty for now, but required structure)
    sensors_3d = {'sensors': []}

    # =========================================================================
    # Launch Arguments
    # =========================================================================

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation time'
    )

    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz',
        default_value='true',
        description='Start RViz2 with MoveIt plugin'
    )

    use_hardware_arg = DeclareLaunchArgument(
        'use_hardware',
        default_value='false',
        description='Start servo driver for hardware control'
    )

    # Get launch configurations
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

    # Joint State Publisher - publishes /joint_states for planning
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

    # Move Group Node - the heart of MoveIt 2
    # Build parameters dict (WITHOUT LaunchConfiguration - that goes separately)
    move_group_params = {}
    move_group_params.update(robot_description)
    move_group_params.update(robot_description_semantic)
    move_group_params.update(robot_description_kinematics)
    move_group_params.update(robot_description_planning)
    move_group_params.update(ompl_planning_pipeline_config)
    move_group_params.update(trajectory_execution)
    move_group_params.update(planning_scene_monitor_parameters)
    move_group_params.update(move_group_capabilities)
    move_group_params.update(sensors_3d)

    move_group_node = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        name='move_group',
        output='screen',
        parameters=[
            move_group_params,
            {'use_sim_time': use_sim_time},  # LaunchConfiguration must be separate
        ],
    )

    # RViz2 with MoveIt configuration
    # RViz also needs robot_description and kinematics for IK queries
    rviz_params = {}
    rviz_params.update(robot_description)
    rviz_params.update(robot_description_semantic)
    rviz_params.update(robot_description_kinematics)

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[
            rviz_params,
            {'use_sim_time': use_sim_time},  # LaunchConfiguration must be separate
        ],
        condition=IfCondition(use_rviz)
    )

    # Servo Driver Node with Smoothing (optional hardware control)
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
                'i2c_address': 0x40,
                'joint_channel_map': [
                    'joint1:0',
                    'joint2:1',
                    'joint3:2',
                    'joint4:3',
                    'joint5:4',
                    'joint6:5',
                ],
                'servo_offsets': [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            },
            {'use_sim_time': use_sim_time},  # LaunchConfiguration must be separate
        ],
        condition=IfCondition(use_hardware)
    )

    return LaunchDescription([
        # Arguments
        use_sim_time_arg,
        use_rviz_arg,
        use_hardware_arg,

        # Nodes (order matters for TF tree)
        robot_state_publisher_node,
        joint_state_publisher_node,
        move_group_node,
        rviz_node,
        servo_driver_node,
    ])
