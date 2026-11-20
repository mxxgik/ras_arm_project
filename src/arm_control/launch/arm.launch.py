"""Lanza el controlador interactivo y el puente serial juntos."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    port = LaunchConfiguration('port')

    return LaunchDescription([
        DeclareLaunchArgument(
            'port',
            default_value='/dev/ttyUSB0',
            description='Serial port of the ESP32'),
        Node(
            package='arm_control',
            executable='interactive_node',
            name='interactive_node',
            output='screen',
        ),
        Node(
            package='arm_control',
            executable='serial_bridge_node',
            name='serial_bridge_node',
            output='screen',
            parameters=[{'port': port}],
        ),
    ])
