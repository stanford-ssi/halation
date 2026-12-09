import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SUBSYSTEMS = ['api', 'control', 'memory', 'lidar', 'viz']


def generate_launch_description():
    launch_dir = get_package_share_directory('rover_bringup')

    args = [DeclareLaunchArgument(name, default_value='true') for name in SUBSYSTEMS]
    includes = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, f'{name}.launch.py')),
            condition=IfCondition(LaunchConfiguration(name)),
        )
        for name in SUBSYSTEMS
    ]

    # The /ping heartbeat runs whatever else is on, so a live rover is always visible.
    bringup = Node(
        package='rover_bringup',
        executable='rover_bringup',
        name='bringup_node',
        output='screen',
    )

    return LaunchDescription(args + [bringup] + includes)
