from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    names = (
        'ground_filtering',
        'cone_filtering',
        'cone_reconstruction',
        'mono_pipeline',
        'stereo_pipeline',
        'ekf_slam',
        'cone_output',
    )
    return LaunchDescription([
        Node(package='fsds_perception', executable=name, name=name, output='screen')
        for name in names
    ])
