#!/usr/bin/env python3
"""
MoveIt 2 Launch File for 6DOF Servo Arm (ROS 2 Jazzy)

CRITICAL FIX: planning_pipelines must be explicitly typed as string array
using proper ROS 2 parameter handling.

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

    # =========================================================================
    # MoveIt 2 Jazzy Parameter Structure
    # CRITICAL: All parameters must be properly typed
    # =========================================================================

    # Robot description
    robot_description = {'robot_description': robot_description_content}
    robot_description_semantic = {'robot_description_semantic': robot_description_semantic_content}

    # Kinematics configuration
    robot_description_kinematics = {'robot_description_kinematics': kinematics_yaml}

    # Joint limits
    robot_description_planning = {'robot_description_planning': joint_limits_yaml}

    # OMPL Planning Pipeline Configuration
    # CRITICAL: Build this structure carefully - NO YAML loading for OMPL
    # The planning_pipelines MUST be a proper list
    ompl_planning_pipeline_config = {
        # This MUST be a list for MoveIt 2 to call as_string_array()
        'planning_pipelines': ['ompl'],
        'default_planning_pipeline': 'ompl',
        # OMPL namespace configuration
        'ompl.planning_plugin': 'ompl_interface/OMPLPlanner',
        'ompl.request_adapters': 'default_planning_request_adapters/ResolveConstraintFrames default_planning_request_adapters/ValidateWorkspaceBounds default_planning_request_adapters/CheckStartStateBounds default_planning_request_adapters/CheckStartStateCollision',
        'ompl.response_adapters': 'default_planning_response_adapters/AddTimeOptimalParameterization default_planning_response_adapters/ValidateSolution default_planning_response_adapters/DisplayMotionPath',
        'ompl.start_state_max_bounds_error': 0.1,
        # Planner configurations - using dot notation for nesting
        'ompl.planner_configs.RRTConnect.type': 'geometric::RRTConnect',
        'ompl.planner_configs.RRTConnect.range': 0.0,
        'ompl.planner_configs.RRTstar.type': 'geometric::RRTstar',
        'ompl.planner_configs.RRTstar.range': 0.0,
        'ompl.planner_configs.RRTstar.goal_bias': 0.05,
        'ompl.planner_configs.PRM.type': 'geometric::PRM',
        'ompl.planner_configs.PRM.max_nearest_neighbors': 10,
        'ompl.planner_configs.EST.type': 'geometric::EST',
        'ompl.planner_configs.EST.range': 0.0,
        'ompl.planner_configs.EST.goal_bias': 0.05,
        'ompl.planner_configs.KPIECE.type': 'geometric::KPIECE',
        'ompl.planner_configs.KPIECE.range': 0.0,
        'ompl.planner_configs.KPIECE.goal_bias': 0.05,
        'ompl.planner_configs.KPIECE.border_fraction': 0.9,
        # Group configurations - arm
        'ompl.arm.default_planner_config': 'RRTConnect',
        'ompl.arm.planner_configs': ['RRTConnect', 'RRTstar', 'PRM', 'EST', 'KPIECE'],
        'ompl.arm.projection_evaluator': 'joints(joint1,joint2,joint3)',
        'ompl.arm.longest_valid_segment_fraction': 0.005,
        'ompl.arm.enforce_joint_model_state_space': True,
        # Group configurations - gripper
        'ompl.gripper.default_planner_config': 'RRTConnect',
        'ompl.gripper.planner_configs': ['RRTConnect'],
        'ompl.gripper.projection_evaluator': 'joints(joint6)',
        'ompl.gripper.longest_valid_segment_fraction': 0.01,
        'ompl.gripper.enforce_joint_model_state_space': True,
        # Group configurations - arm_with_gripper
        'ompl.arm_with_gripper.default_planner_config': 'RRTConnect',
        'ompl.arm_with_gripper.planner_configs': ['RRTConnect', 'RRTstar', 'PRM'],
        'ompl.arm_with_gripper.projection_evaluator': 'joints(joint1,joint2,joint3)',
        'ompl.arm_with_gripper.longest_valid_segment_fraction': 0.005,
        'ompl.arm_with_gripper.enforce_joint_model_state_space': True,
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

    # Trajectory execution (disabled - no controller)
    trajectory_execution_params = {
        'moveit_manage_controllers': False,
        'trajectory_execution.allowed_execution_duration_scaling': 1.2,
        'trajectory_execution.allowed_goal_duration_margin': 0.5,
        'trajectory_execution.allowed_start_tolerance': 0.01,
        'trajectory_execution.execution_duration_monitoring': False,
    }

    # Move group capabilities - as string (not array)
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

    # Move Group Node
    # Pass each parameter dict separately to ensure proper typing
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
    # FIXED: Changed smootherstep to smoothstep
    servo_driver_node = Node(
        package='servoarm_description',
        executable='servo_driver',
        name='servo_driver',
        output='screen',
        parameters=[
            {
                'max_step_degrees': 0.5,
                'loop_rate_hz': 50.0,
                'smoothing_algorithm': 'smoothstep',  # FIXED: was smootherstep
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
