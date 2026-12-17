from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='fsds_planning',
            executable='planning',
            name='planning',
            output='screen',
        ),
    ])
