from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    names = (
        'lidar_pipeline',
        'mono_pipeline',
        'stereo_pipeline',
    )
    return LaunchDescription([
        Node(package='fsds_perception', executable=name, name=name, output='screen')
        for name in names
    ])
