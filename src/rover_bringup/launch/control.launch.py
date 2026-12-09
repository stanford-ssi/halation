from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='rover_control',
            executable='motor_control',
            name='motor_control',
            output='screen',
        ),
    ])
