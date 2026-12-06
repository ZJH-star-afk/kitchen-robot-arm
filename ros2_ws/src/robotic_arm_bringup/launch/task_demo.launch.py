from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    moveit_share = Path(
        get_package_share_directory('robotic_arm_moveit_config')
    )
    tasks_share = Path(get_package_share_directory('robotic_arm_tasks'))

    enable_rviz = LaunchConfiguration('enable_rviz')
    task_server_launch = tasks_share / 'launch'
    task_server_launch = (
        task_server_launch / 'arm_motion_task_server.launch.py'
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'enable_rviz',
            default_value='true',
            description='Start RViz with the MoveIt MotionPlanning plugin.',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(moveit_share / 'launch' / 'demo.launch.py')
            ),
            launch_arguments={'use_rviz': enable_rviz}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(task_server_launch)
            ),
        ),
    ])
