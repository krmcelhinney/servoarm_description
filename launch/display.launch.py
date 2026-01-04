"""Launch file to display the robot arm in RViz and run the servo driver."""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node


def generate_launch_description():
    """Generate launch description for servo arm visualization and control."""

    # Get package share directory
    pkg_share = get_package_share_directory('servoarm_description')

    # Path to URDF file
    urdf_file = os.path.join(pkg_share, 'urdf', 'arm.urdf')

    # Read URDF content
    with open(urdf_file, 'r') as f:
        robot_description = f.read()

    # Declare launch arguments
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_gui = LaunchConfiguration('use_gui')
    use_hardware = LaunchConfiguration('use_hardware')

    return LaunchDescription([
        # Launch arguments
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation time'
        ),
        DeclareLaunchArgument(
            'use_gui',
            default_value='true',
            description='Use joint_state_publisher_gui for manual joint control'
        ),
        DeclareLaunchArgument(
            'use_hardware',
            default_value='true',
            description='Run the servo driver node for hardware control'
        ),

        # Robot State Publisher - publishes TF transforms from URDF
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': robot_description,
                'use_sim_time': use_sim_time,
            }]
        ),

        # Joint State Publisher GUI - manual joint control sliders
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            name='joint_state_publisher_gui',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
        ),

        # Servo Driver Node - controls physical servos
        Node(
            package='servoarm_description',
            executable='servo_driver',
            name='servo_driver',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                # Override channel mapping if needed
                # 'joint_channel_map': ['joint1:0', 'joint2:1', ...],
                # 'servo_offsets': [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            }]
        ),
    ])
