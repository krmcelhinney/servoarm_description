#!/usr/bin/env python3
"""
Launch file to display the 6DOF robot arm in RViz2 and run the servo driver.

This launch file starts:
1. robot_state_publisher - Publishes TF transforms from URDF
2. joint_state_publisher_gui - GUI sliders for manual joint control
3. rviz2 - 3D visualization
4. servo_driver - Hardware control via PCA9685 (optional)
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Generate launch description for servo arm visualization and control."""

    # Get package share directory
    pkg_share = get_package_share_directory('servoarm_description')

    # File paths
    urdf_file = os.path.join(pkg_share, 'urdf', 'arm.urdf')
    rviz_config_file = os.path.join(pkg_share, 'rviz', 'display.rviz')

    # Read URDF content directly
    with open(urdf_file, 'r') as f:
        robot_description_content = f.read()

    # Declare launch arguments
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation time if true'
    )

    use_gui_arg = DeclareLaunchArgument(
        'use_gui',
        default_value='true',
        description='Start joint_state_publisher_gui for manual joint control'
    )

    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz',
        default_value='true',
        description='Start RViz2 for visualization'
    )

    use_hardware_arg = DeclareLaunchArgument(
        'use_hardware',
        default_value='true',
        description='Start the servo driver node for PCA9685 hardware control'
    )

    # Get launch configurations
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_gui = LaunchConfiguration('use_gui')
    use_rviz = LaunchConfiguration('use_rviz')
    use_hardware = LaunchConfiguration('use_hardware')

    # Robot State Publisher Node
    # Publishes the robot URDF to /robot_description and TF transforms
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description_content,
            'use_sim_time': use_sim_time,
        }]
    )

    # Joint State Publisher GUI Node
    # Provides sliders to manually control joint positions
    joint_state_publisher_gui_node = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
        }],
        condition=IfCondition(use_gui)
    )

    # Joint State Publisher (without GUI) - fallback when GUI is disabled
    joint_state_publisher_node = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
        }],
        condition=UnlessCondition(use_gui)
    )

    # RViz2 Node
    # 3D visualization of the robot model
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_file],
        parameters=[{
            'use_sim_time': use_sim_time,
        }],
        condition=IfCondition(use_rviz)
    )

    # Servo Driver Node
    # Controls physical servos via PCA9685 I2C driver
    servo_driver_node = Node(
        package='servoarm_description',
        executable='servo_driver',
        name='servo_driver',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            # Joint to PCA9685 channel mapping
            'joint_channel_map': [
                'joint1:0',  # Base rotation
                'joint2:1',  # Shoulder
                'joint3:2',  # Elbow
                'joint4:3',  # Wrist pitch
                'joint5:4',  # Wrist rotation
                'joint6:5',  # Gripper
            ],
            # Servo offsets in degrees (adjust for mechanical alignment)
            'servo_offsets': [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            # PCA9685 I2C address
            'i2c_address': 0x40,
        }],
        condition=IfCondition(use_hardware)
    )

    return LaunchDescription([
        # Launch arguments
        use_sim_time_arg,
        use_gui_arg,
        use_rviz_arg,
        use_hardware_arg,

        # Nodes
        robot_state_publisher_node,
        joint_state_publisher_gui_node,
        joint_state_publisher_node,
        rviz_node,
        servo_driver_node,
    ])
