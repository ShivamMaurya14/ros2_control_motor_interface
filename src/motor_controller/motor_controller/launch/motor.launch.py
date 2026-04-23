"""
🚀 MOTOR CONTROL LAUNCH FILE

This launch file starts the full ros2_control stack. 
Supports both physical hardware and simulation.

USE: 
- Hardware: ros2 launch motor_controller motor.launch.py
- Simulation: ros2 launch motor_controller motor.launch.py use_mock_hardware:=true
"""

import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution, FindExecutable
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.event_handlers import OnProcessExit

def generate_launch_description():
    # Declare arguments
    use_mock_hardware_arg = DeclareLaunchArgument(
        'use_mock_hardware',
        default_value='false',
        description='Start robot with mock hardware mirror.'
    )

    use_mock_hardware = LaunchConfiguration('use_mock_hardware')

    # Get URDF via xacro
    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name='xacro')]),
            ' ',
            PathJoinSubstitution(
                [FindPackageShare('motor_controller'), 'urdf', 'motor.urdf.xacro']
            ),
            ' ',
            'use_mock_hardware:=', use_mock_hardware,
        ]
    )
    robot_description = {'robot_description': robot_description_content}

    # Configuration for controllers
    motor_controllers = PathJoinSubstitution(
        [FindPackageShare('motor_controller'), 'config', 'controllers.yaml']
    )

    # Configuration for RViz
    rviz_config_file = PathJoinSubstitution(
        [FindPackageShare('motor_controller'), 'rviz', 'display.rviz']
    )

    # Node: Controller Manager
    control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[robot_description, motor_controllers],
        output='both',
    )

    # Node: Robot State Publisher
    robot_state_pub_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='both',
        parameters=[robot_description],
    )

    # Node: RViz
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='log',
        arguments=['-d', rviz_config_file],
    )

    # Spawner: Joint State Broadcaster
    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
    )
    
    # Spawner: Motor Controller
    motor_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['motor_controller', '--controller-manager', '/controller_manager'],
    )

    # Event Handlers for staged startup
    delay_rviz_after_joint_state_broadcaster_spawner = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[rviz_node],
        )
    )

    delay_motor_controller_spawner_after_joint_state_broadcaster_spawner = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[motor_controller_spawner],
        )
    )

    return LaunchDescription([
        use_mock_hardware_arg,
        control_node,
        robot_state_pub_node,
        joint_state_broadcaster_spawner,
        delay_rviz_after_joint_state_broadcaster_spawner,
        delay_motor_controller_spawner_after_joint_state_broadcaster_spawner,
    ])