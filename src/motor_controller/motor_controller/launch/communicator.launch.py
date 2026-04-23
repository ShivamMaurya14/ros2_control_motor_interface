import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    # Declare arguments
    device_arg = DeclareLaunchArgument(
        'device', default_value='/dev/ttyACM0',
        description='Serial device path'
    )
    
    baud_rate_arg = DeclareLaunchArgument(
        'baud_rate', default_value='115200',
        description='Serial baud rate'
    )

    mode_arg = DeclareLaunchArgument(
        'mode', default_value='uart',
        description='Communication mode: uart or microros'
    )

    # UART Communicator Node
    uart_node = Node(
        package='motor_controller',
        executable='uart_communicator',
        name='uart_communicator',
        parameters=[{
            'device': LaunchConfiguration('device'),
            'baud_rate': LaunchConfiguration('baud_rate'),
        }],
        condition=LaunchConfiguration('mode') == 'uart'
    )

    # Micro-ROS Communicator Node
    # Note: This assumes the micro-ros-agent is already running
    microros_node = Node(
        package='motor_controller',
        executable='micro_ros_communicator',
        name='micro_ros_communicator',
        condition=LaunchConfiguration('mode') == 'microros'
    )

    return LaunchDescription([
        device_arg,
        baud_rate_arg,
        mode_arg,
        uart_node,
        microros_node
    ])
