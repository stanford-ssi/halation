from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='foxglove_bridge',
            executable='foxglove_bridge',
            name='foxglove_bridge',
            output='screen',
            parameters=[{
                'port': 8765,
                'address': '0.0.0.0',
                'topic_whitelist': ['/rslidar_points', '/rslidar_imu_data', '/slam/.*', '/tf', '/tf_static'],
                'send_buffer_limit': 30000000,
            }],
        ),
    ])
