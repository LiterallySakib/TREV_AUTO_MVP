"""FSDS manual-driving stack. Start before the bridge sends its track."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('foxglove', default_value='false', description='Serve SLAM on port 8765'),
        Node(package='foxglove_bridge', executable='foxglove_bridge', output='screen',
             condition=IfCondition(LaunchConfiguration('foxglove')),
             parameters=[{'port': 8765, 'capabilities': ['connectionGraph'],
                          'topic_whitelist': ['^/slam/.*$', '^/tf$', '^/state_estimation/velocity$'],
                          'sysinfo': False}]),
        Node(package='fsds_state_estimation', executable='velocity_estimator', output='screen'),
        Node(package='fsds_slam', executable='simulated_cones', output='screen'),
        Node(package='fsds_slam', executable='slam', output='screen'),
    ])
