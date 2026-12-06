from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PathJoinSubstitution
from launch.substitutions import PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    description_share = Path(
        get_package_share_directory('robotic_arm_description')
    )
    robot_xacro = description_share / 'urdf' / 'robotic_arm.urdf.xacro'
    controllers_yaml = description_share / 'config' / 'ros2_controllers.yaml'
    joint_hardware_yaml = description_share / 'config' / 'joint_hardware.yaml'
    rviz_config = description_share / 'rviz' / 'robotic_arm_display.rviz'
    gazebo_launch = PathJoinSubstitution([
        FindPackageShare('gazebo_ros'),
        'launch',
        'gazebo.launch.py',
    ])

    hardware = LaunchConfiguration('hardware')
    enable_control_rviz = LaunchConfiguration('enable_control_rviz')
    canfd_dev_sn = LaunchConfiguration('canfd_dev_sn')
    canfd_nom_baud = LaunchConfiguration('canfd_nom_baud')
    canfd_dat_baud = LaunchConfiguration('canfd_dat_baud')
    use_gazebo_condition = PythonExpression(["'", hardware, "' == 'gazebo'"])
    use_gazebo = PythonExpression(["'true' if '", hardware, "' == 'gazebo' else 'false'"])
    mock_hardware = PythonExpression(["'false' if '", hardware, "' == 'real' else 'true'"])
    robot_description = Command([
        'xacro ',
        str(robot_xacro),
        ' use_sim:=',
        use_gazebo,
        ' mock_hardware:=',
        mock_hardware,
        ' canfd_dev_sn:=',
        canfd_dev_sn,
        ' canfd_nom_baud:=',
        canfd_nom_baud,
        ' canfd_dat_baud:=',
        canfd_dat_baud,
        ' joint_params_path:=',
        str(joint_hardware_yaml),
        ' controllers_yaml_path:=',
        str(controllers_yaml),
    ])

    control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[
            {'robot_description': robot_description},
            str(controllers_yaml),
        ],
        output='screen',
        condition=UnlessCondition(use_gazebo_condition),
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description}],
        output='screen',
    )

    joint_state_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster'],
        output='screen',
    )

    arm_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['arm_controller'],
        output='screen',
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gazebo_launch),
        condition=IfCondition(use_gazebo_condition),
    )

    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-topic', 'robot_description', '-entity', 'robotic_arm'],
        condition=IfCondition(use_gazebo_condition),
        output='screen',
    )

    gripper_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['gripper_controller'],
        output='screen',
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', str(rviz_config)],
        condition=IfCondition(enable_control_rviz),
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'hardware',
            default_value='mock',
            choices=['mock', 'gazebo', 'real'],
            description='Select hardware backend: mock, gazebo, or real.',
        ),
        DeclareLaunchArgument(
            'enable_control_rviz',
            default_value='false',
            description='Start the control-chain RViz view without joint_state_publisher_gui.',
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
        robot_state_publisher,
        gazebo,
        spawn_entity,
        control_node,
        joint_state_spawner,
        arm_controller_spawner,
        gripper_controller_spawner,
        rviz_node,
    ])
