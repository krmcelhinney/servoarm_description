#!/usr/bin/env python3
"""
MoveIt 2 Launch File for 6DOF Servo Arm (ROS 2 Jazzy Compatible)

IMPORTANT: ROS 2 Jazzy parameter requirements:
- Only scalar types allowed: bool, int, float, str, bytes
- Arrays must be homogeneous (all same type)
- No tuples, no empty lists, no None values
- Nested dicts OK but leaves must be valid scalars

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


def sanitize_params(params: dict, prefix: str = "") -> dict:
    """
    Recursively sanitize parameters for ROS 2 Jazzy compatibility.

    - Removes None values and empty dicts
    - Converts lists to space-separated strings (for string lists)
    - Converts tuples to lists
    - Ensures all leaf values are valid ROS 2 parameter types
    """
    result = {}

    for key, value in params.items():
        full_key = f"{prefix}.{key}" if prefix else key

        if value is None:
            continue
        elif isinstance(value, dict):
            if not value:  # Empty dict
                continue
            sanitized = sanitize_params(value, full_key)
            if sanitized:  # Only add non-empty dicts
                result[key] = sanitized
        elif isinstance(value, tuple):
            # Convert tuple to list, then process
            value = list(value)
            if not value:  # Empty
                continue
            if all(isinstance(v, str) for v in value):
                result[key] = ' '.join(value)
            elif all(isinstance(v, (int, float)) for v in value):
                result[key] = list(value)
            else:
                result[key] = [str(v) for v in value]
        elif isinstance(value, list):
            if not value:  # Empty list - skip
                continue
            # Convert list of strings to space-separated string for compatibility
            if all(isinstance(v, str) for v in value):
                result[key] = ' '.join(value)
            elif all(isinstance(v, bool) for v in value):
                result[key] = value  # Keep bool list
            elif all(isinstance(v, int) for v in value):
                result[key] = value  # Keep int list
            elif all(isinstance(v, float) for v in value):
                result[key] = value  # Keep float list
            else:
                # Mixed types - convert to string
                result[key] = ' '.join(str(v) for v in value)
        elif isinstance(value, (bool, int, float, str, bytes)):
            result[key] = value
        else:
            # Unknown type - convert to string
            result[key] = str(value)

    return result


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

    # Load and sanitize YAML configurations
    kinematics_yaml = sanitize_params(
        load_yaml('servoarm_description', 'config/moveit/kinematics.yaml')
    )
    joint_limits_yaml = sanitize_params(
        load_yaml('servoarm_description', 'config/moveit/joint_limits.yaml')
    )

    # =========================================================================
    # Build MoveIt 2 Parameters (Jazzy Compatible)
    # =========================================================================

    # Robot descriptions (strings)
    robot_description = {'robot_description': robot_description_content}
    robot_description_semantic = {'robot_description_semantic': robot_description_semantic_content}

    # Kinematics under proper namespace
    robot_description_kinematics = {}
    if kinematics_yaml:
        robot_description_kinematics = {'robot_description_kinematics': kinematics_yaml}

    # Joint limits under proper namespace
    robot_description_planning = {}
    if joint_limits_yaml:
        robot_description_planning = {'robot_description_planning': joint_limits_yaml}

    # OMPL Configuration - built manually to avoid YAML list issues
    # The planning_pipelines parameter needs special handling in Jazzy
    ompl_planning_config = {
        'planning_plugin': 'ompl_interface/OMPLPlanner',
        'request_adapters': 'default_planning_request_adapters/ResolveConstraintFrames default_planning_request_adapters/ValidateWorkspaceBounds default_planning_request_adapters/CheckStartStateBounds default_planning_request_adapters/CheckStartStateCollision',
        'response_adapters': 'default_planning_response_adapters/AddTimeOptimalParameterization default_planning_response_adapters/ValidateSolution default_planning_response_adapters/DisplayMotionPath',
        'start_state_max_bounds_error': 0.1,
        # Planner configs - nested dict structure
        'planner_configs': {
            'RRTConnect': {
                'type': 'geometric::RRTConnect',
                'range': 0.0,
            },
            'RRTstar': {
                'type': 'geometric::RRTstar',
                'range': 0.0,
                'goal_bias': 0.05,
            },
            'PRM': {
                'type': 'geometric::PRM',
                'max_nearest_neighbors': 10,
            },
            'EST': {
                'type': 'geometric::EST',
                'range': 0.0,
                'goal_bias': 0.05,
            },
            'KPIECE': {
                'type': 'geometric::KPIECE',
                'range': 0.0,
                'goal_bias': 0.05,
                'border_fraction': 0.9,
            },
        },
        # Group configurations - use strings instead of lists
        'arm': {
            'default_planner_config': 'RRTConnect',
            'planner_configs': 'RRTConnect RRTstar PRM EST KPIECE',
            'projection_evaluator': 'joints(joint1,joint2,joint3)',
            'longest_valid_segment_fraction': 0.005,
            'enforce_joint_model_state_space': True,
        },
        'gripper': {
            'default_planner_config': 'RRTConnect',
            'planner_configs': 'RRTConnect',
            'projection_evaluator': 'joints(joint6)',
            'longest_valid_segment_fraction': 0.01,
            'enforce_joint_model_state_space': True,
        },
        'arm_with_gripper': {
            'default_planner_config': 'RRTConnect',
            'planner_configs': 'RRTConnect RRTstar PRM EST KPIECE',
            'projection_evaluator': 'joints(joint1,joint2,joint3)',
            'longest_valid_segment_fraction': 0.005,
            'enforce_joint_model_state_space': True,
        },
    }

    # Planning pipelines configuration
    planning_pipelines_config = {
        'planning_pipelines': 'ompl',  # String, not list
        'default_planning_pipeline': 'ompl',
        'ompl': ompl_planning_config,
    }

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

    # Move group capabilities
    move_group_capabilities = {
        'capabilities': 'move_group/MoveGroupCartesianPathService move_group/MoveGroupExecuteTrajectoryAction move_group/MoveGroupKinematicsService move_group/MoveGroupMoveAction move_group/MoveGroupPickPlaceAction move_group/MoveGroupPlanService move_group/MoveGroupQueryPlannersService move_group/MoveGroupStateValidationService move_group/MoveGroupGetPlanningSceneService',
    }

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

    # Joint State Publisher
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

    # Move Group Node - build params dict carefully
    move_group_params = {}
    move_group_params.update(robot_description)
    move_group_params.update(robot_description_semantic)
    if robot_description_kinematics:
        move_group_params.update(robot_description_kinematics)
    if robot_description_planning:
        move_group_params.update(robot_description_planning)
    move_group_params.update(planning_pipelines_config)
    move_group_params.update(trajectory_execution)
    move_group_params.update(planning_scene_monitor_parameters)
    move_group_params.update(move_group_capabilities)

    # Final sanitization pass
    move_group_params = sanitize_params(move_group_params)

    move_group_node = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        name='move_group',
        output='screen',
        parameters=[
            move_group_params,
            {'use_sim_time': use_sim_time},
        ],
    )

    # RViz2 with MoveIt configuration
    rviz_params = {}
    rviz_params.update(robot_description)
    rviz_params.update(robot_description_semantic)
    if robot_description_kinematics:
        rviz_params.update(robot_description_kinematics)
    rviz_params = sanitize_params(rviz_params)

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[
            rviz_params,
            {'use_sim_time': use_sim_time},
        ],
        condition=IfCondition(use_rviz)
    )

    # Servo Driver Node (optional hardware control)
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
                'i2c_address': 64,  # 0x40 as int
                'joint1_channel': 0,
                'joint2_channel': 1,
                'joint3_channel': 2,
                'joint4_channel': 3,
                'joint5_channel': 4,
                'joint6_channel': 5,
                'joint1_offset': 0.0,
                'joint2_offset': 0.0,
                'joint3_offset': 0.0,
                'joint4_offset': 0.0,
                'joint5_offset': 0.0,
                'joint6_offset': 0.0,
            },
            {'use_sim_time': use_sim_time},
        ],
        condition=IfCondition(use_hardware)
    )

    return LaunchDescription([
        # Arguments
        use_sim_time_arg,
        use_rviz_arg,
        use_hardware_arg,

        # Nodes
        robot_state_publisher_node,
        joint_state_publisher_node,
        move_group_node,
        rviz_node,
        servo_driver_node,
    ])
