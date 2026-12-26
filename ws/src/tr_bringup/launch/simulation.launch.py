import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config_dir = os.path.join(get_package_share_directory('tr_simulation'), 'config')
    return LaunchDescription([
        Node(
            package='tr_simulation',
            executable='fsds_adapter_node',
            name='fsds_adapter_node',
            output='screen',
            parameters=[
                os.path.join(config_dir, 'gps_noise.yaml'),
                os.path.join(config_dir, 'imu_noise.yaml'),
                os.path.join(config_dir, 'sensor_config.yaml'),
            ],
        ),
    ])
