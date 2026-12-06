from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    description_share = Path(
        get_package_share_directory('robotic_arm_description')
    )
    display_launch = description_share / 'launch' / 'display.launch.py'
    enable_gui = LaunchConfiguration('enable_gui')

    return LaunchDescription([
        DeclareLaunchArgument(
            'enable_gui',
            default_value='true',
            description='Start joint_state_publisher_gui for manual joint control.',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(display_launch)),
            launch_arguments={'use_gui': enable_gui}.items(),
        ),
    ])
