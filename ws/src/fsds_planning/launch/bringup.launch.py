import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    perception = os.path.join(
        get_package_share_directory('fsds_perception'),
        'launch',
        'perception.launch.py',
    )
    planning = os.path.join(
        get_package_share_directory('fsds_planning'),
        'launch',
        'planning.launch.py',
    )
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(perception)),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(planning)),
    ])
