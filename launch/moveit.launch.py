#!/usr/bin/env python3
"""
MoveIt 2 Launch File for 6DOF Servo Arm

This launch file starts:
1. robot_state_publisher - Publishes robot URDF and TF
2. move_group - MoveIt motion planning node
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
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def load_yaml(package_name, file_path):
    """Load a YAML file from a package."""
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)
    try:
        with open(absolute_file_path, 'r') as file:
            return yaml.safe_load(file)
    except Exception as e:
        print(f"Error loading {absolute_file_path}: {e}")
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

    # Robot description parameters
    robot_description = {'robot_description': robot_description_content}
    robot_description_semantic = {'robot_description_semantic': robot_description_semantic_content}

    # Load MoveIt configuration files
    kinematics_yaml = load_yaml('servoarm_description', 'config/moveit/kinematics.yaml')
    joint_limits_yaml = load_yaml('servoarm_description', 'config/moveit/joint_limits.yaml')
    ompl_planning_yaml = load_yaml('servoarm_description', 'config/moveit/ompl_planning.yaml')
    moveit_controllers_yaml = load_yaml('servoarm_description', 'config/moveit/moveit_controllers.yaml')

    # Planning configuration
    planning_config = {
        'move_group': {
            'planning_plugin': 'ompl_interface/OMPLPlanner',
            'request_adapters': 'default_planner_request_adapters/AddTimeOptimalParameterization '
                               'default_planner_request_adapters/ResolveConstraintFrames '
                               'default_planner_request_adapters/FixWorkspaceBounds '
                               'default_planner_request_adapters/FixStartStateBounds '
                               'default_planner_request_adapters/FixStartStateCollision '
                               'default_planner_request_adapters/FixStartStatePathConstraints',
            'start_state_max_bounds_error': 0.1,
        }
    }

    # Trajectory execution configuration
    trajectory_execution = {
        'moveit_manage_controllers': True,
        'trajectory_execution.allowed_execution_duration_scaling': 1.2,
        'trajectory_execution.allowed_goal_duration_margin': 0.5,
        'trajectory_execution.allowed_start_tolerance': 0.01,
    }

    # Planning scene monitor configuration
    planning_scene_monitor = {
        'publish_planning_scene': True,
        'publish_geometry_updates': True,
        'publish_state_updates': True,
        'publish_transforms_updates': True,
    }

    # Declare launch arguments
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

    # Move Group Node
    move_group_node = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        name='move_group',
        output='screen',
        parameters=[
            robot_description,
            robot_description_semantic,
            kinematics_yaml,
            ompl_planning_yaml,
            joint_limits_yaml,
            moveit_controllers_yaml,
            trajectory_execution,
            planning_scene_monitor,
            planning_config,
            {'use_sim_time': use_sim_time},
        ],
    )

    # RViz2 with MoveIt configuration
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[
            robot_description,
            robot_description_semantic,
            kinematics_yaml,
            {'use_sim_time': use_sim_time},
        ],
        condition=IfCondition(use_rviz)
    )

    # Joint State Publisher (provides initial joint states)
    # MoveIt will take over joint state publishing during planning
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

    # Servo Driver Node with Smoothing
    servo_driver_node = Node(
        package='servoarm_description',
        executable='servo_driver',
        name='servo_driver',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            # Smoothing parameters
            'max_step_degrees': 0.5,          # Max degrees per loop iteration
            'loop_rate_hz': 50.0,             # Control loop frequency
            'smoothing_algorithm': 'smoothstep',  # 'linear', 'smoothstep', 'exponential'
            'smoothing_factor': 0.15,         # For exponential smoothing
            # Hardware parameters
            'i2c_address': 0x40,
            # Joint mapping
            'joint_channel_map': [
                'joint1:0',
                'joint2:1',
                'joint3:2',
                'joint4:3',
                'joint5:4',
                'joint6:5',
            ],
            'servo_offsets': [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        }],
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
