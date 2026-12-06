from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    tasks_share = Path(get_package_share_directory('robotic_arm_tasks'))
    preset_file = tasks_share / 'config' / 'preset_motions.yaml'
    moveit_config = (
        MoveItConfigsBuilder(
            'robotic_arm',
            package_name='robotic_arm_moveit_config',
        )
        .to_moveit_configs()
    )

    return LaunchDescription([
        Node(
            package='robotic_arm_tasks',
            executable='arm_motion_task_server',
            name='arm_motion_task_server',
            output='screen',
            parameters=[
                moveit_config.robot_description,
                moveit_config.robot_description_semantic,
                moveit_config.robot_description_kinematics,
                str(preset_file),
                {
                    'planning_group': 'arm',
                    'home_state_name': 'home',
                    'expected_joint_count': 6,
                    'default_velocity_scale': 0.1,
                    'default_acceleration_scale': 0.1,
                    'cartesian_step': 0.01,
                    'cartesian_jump_threshold': 0.0,
                    'min_cartesian_fraction': 0.9,
                }
            ],
        )
    ])
