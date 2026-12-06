from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    host = LaunchConfiguration('host')
    port = LaunchConfiguration('port')
    trajectory_duration = LaunchConfiguration('trajectory_duration')
    max_joint_speed = LaunchConfiguration('max_joint_speed')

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
        DeclareLaunchArgument(
            'trajectory_duration',
            default_value='2.0',
            description='Minimum arm trajectory duration in seconds.',
        ),
        DeclareLaunchArgument(
            'max_joint_speed',
            default_value='0.25',
            description='Dashboard arm command speed limit in rad/s.',
        ),
        Node(
            package='robotic_arm_dashboard',
            executable='joint_debug_dashboard.py',
            name='joint_debug_dashboard',
            parameters=[{
                'host': host,
                'port': port,
                'trajectory_duration': trajectory_duration,
                'max_joint_speed': max_joint_speed,
            }],
            output='screen',
        ),
    ])
