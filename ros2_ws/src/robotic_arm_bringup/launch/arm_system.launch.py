from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    bringup_share = Path(get_package_share_directory('robotic_arm_bringup'))
    moveit_share = Path(get_package_share_directory('robotic_arm_moveit_config'))
    tasks_share = Path(get_package_share_directory('robotic_arm_tasks'))

    hardware = LaunchConfiguration('hardware')
    enable_rviz = LaunchConfiguration('enable_rviz')
    enable_moveit = LaunchConfiguration('enable_moveit')
    enable_task_server = LaunchConfiguration('enable_task_server')
    canfd_dev_sn = LaunchConfiguration('canfd_dev_sn')
    canfd_nom_baud = LaunchConfiguration('canfd_nom_baud')
    canfd_dat_baud = LaunchConfiguration('canfd_dat_baud')

    sim_control_core_launch = bringup_share / 'launch' / '_sim_control_core.launch.py'
    move_group_launch = moveit_share / 'launch' / 'move_group.launch.py'
    moveit_rviz_launch = moveit_share / 'launch' / 'moveit_rviz.launch.py'
    task_server_launch = tasks_share / 'launch' / 'arm_motion_task_server.launch.py'

    return LaunchDescription([
        DeclareLaunchArgument(
            'hardware',
            default_value='mock',
            choices=['mock', 'gazebo', 'real'],
            description='Select hardware backend: mock, gazebo, or real.',
        ),
        DeclareLaunchArgument(
            'enable_rviz',
            default_value='true',
            description='Start RViz with the MoveIt MotionPlanning plugin.',
        ),
        DeclareLaunchArgument(
            'enable_moveit',
            default_value='true',
            description='Start move_group for motion planning.',
        ),
        DeclareLaunchArgument(
            'enable_task_server',
            default_value='true',
            description='Start the /arm/execute_motion task server.',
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
                'enable_control_rviz': 'false',
                'canfd_dev_sn': canfd_dev_sn,
                'canfd_nom_baud': canfd_nom_baud,
                'canfd_dat_baud': canfd_dat_baud,
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(move_group_launch)),
            condition=IfCondition(enable_moveit),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(moveit_rviz_launch)),
            condition=IfCondition(enable_rviz),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(task_server_launch)),
            condition=IfCondition(enable_task_server),
        ),
    ])
