"""Launch file for control loop profiling recorder."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    output_dir_arg = DeclareLaunchArgument(
        'output_dir',
        default_value='/tmp/control_loop_data',
        description='Directory to write profiling CSV files',
    )
    prefix_arg = DeclareLaunchArgument(
        'filename_prefix',
        default_value='profiling',
        description='Prefix for profiling CSV filenames',
    )

    recorder_node = Node(
        package='robotic_arm_comm',
        executable='control_loop_recorder.py',
        name='control_loop_recorder',
        parameters=[{
            'output_dir': LaunchConfiguration('output_dir'),
            'filename_prefix': LaunchConfiguration('filename_prefix'),
        }],
        output='screen',
    )

    return LaunchDescription([
        output_dir_arg,
        prefix_arg,
        recorder_node,
    ])
