from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    dashboard_share = Path(get_package_share_directory('robotic_arm_dashboard'))
    dashboard_launch = dashboard_share / 'launch' / 'dashboard.launch.py'

    host = LaunchConfiguration('host')
    port = LaunchConfiguration('port')

    return LaunchDescription([
        DeclareLaunchArgument(
            'host',
            default_value='127.0.0.1',
            description='Dashboard bind host.',
        ),
        DeclareLaunchArgument(
            'port',
            default_value='8765',
            description='Dashboard HTTP port.',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(dashboard_launch)),
            launch_arguments={
                'host': host,
                'port': port,
            }.items(),
        ),
    ])
