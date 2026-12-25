import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    gps_config = os.path.join(
        get_package_share_directory('tr_simulation'), 'config', 'gps_noise.yaml'
    )
    return LaunchDescription([
        Node(
            package='tr_simulation',
            executable='fsds_adapter_node',
            name='fsds_adapter_node',
            output='screen',
            parameters=[gps_config],
        ),
    ])
