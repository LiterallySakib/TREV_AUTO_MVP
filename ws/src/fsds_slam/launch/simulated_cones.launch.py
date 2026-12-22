from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='fsds_slam', executable='simulated_cones', output='screen'),
    ])
