from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    moveit_share = Path(
        get_package_share_directory('robotic_arm_moveit_config')
    )
    demo_launch = moveit_share / 'launch' / 'demo.launch.py'

    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(demo_launch)),
        ),
    ])
