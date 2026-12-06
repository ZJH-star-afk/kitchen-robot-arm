from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    bringup_share = Path(
        get_package_share_directory('robotic_arm_bringup')
    )
    sim_control_core_launch = bringup_share / 'launch' / '_sim_control_core.launch.py'
    hardware = LaunchConfiguration('hardware')
    enable_rviz = LaunchConfiguration('enable_rviz')
    canfd_dev_sn = LaunchConfiguration('canfd_dev_sn')
    canfd_nom_baud = LaunchConfiguration('canfd_nom_baud')
    canfd_dat_baud = LaunchConfiguration('canfd_dat_baud')

    return LaunchDescription([
        DeclareLaunchArgument(
            'hardware',
            default_value='mock',
            choices=['mock', 'gazebo', 'real'],
            description='Select hardware backend: mock, gazebo, or real.',
        ),
        DeclareLaunchArgument(
            'enable_rviz',
            default_value='false',
            description='Start the control-chain RViz view.',
        ),
        DeclareLaunchArgument(
            'canfd_dev_sn',
            default_value='',
            description='Damiao U2CANFD device serial number.',
        ),
        DeclareLaunchArgument(
            'canfd_nom_baud',
            default_value='1000000',
            description='CANFD nominal baud rate.',
        ),
        DeclareLaunchArgument(
            'canfd_dat_baud',
            default_value='5000000',
            description='CANFD data baud rate.',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(sim_control_core_launch)),
            launch_arguments={
                'hardware': hardware,
                'enable_control_rviz': enable_rviz,
                'canfd_dev_sn': canfd_dev_sn,
                'canfd_nom_baud': canfd_nom_baud,
                'canfd_dat_baud': canfd_dat_baud,
            }.items(),
        ),
    ])
