"""FSDS manual-driving stack. Start before the bridge sends its track."""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='fsds_state_estimation', executable='velocity_estimator', output='screen'),
        Node(package='fsds_slam', executable='simulated_cones', output='screen'),
        Node(package='fsds_slam', executable='slam', output='screen'),
    ])
