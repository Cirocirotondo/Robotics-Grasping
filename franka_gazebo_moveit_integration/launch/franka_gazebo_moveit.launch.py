import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Declare arguments
    robot_type_arg = DeclareLaunchArgument(
        'robot_type',
        default_value='fr3',
        description='Robot type (e.g., fr3, fp3)'
    )
    load_gripper_arg = DeclareLaunchArgument(
        'load_gripper',
        default_value='false',
        description='Whether to load the gripper'
    )
    franka_hand_arg = DeclareLaunchArgument(
        'franka_hand',
        default_value='franka_hand',
        description='End-effector ID'
    )
    robot_ip_arg = DeclareLaunchArgument(
        'robot_ip',
        default_value='dont-care',
        description='Robot IP (for MoveIt)'
    )
    use_fake_hardware_arg = DeclareLaunchArgument(
        'use_fake_hardware',
        default_value='true',
        description='Use fake hardware for MoveIt'
    )
    arm_prefix_arg = DeclareLaunchArgument(
        'arm_prefix',
        default_value='',
        description='Arm prefix for MoveIt'
    )
    fake_sensor_commands_arg = DeclareLaunchArgument(
        'fake_sensor_commands',
        default_value='false',
        description='Fake sensor commands for MoveIt'
    )

    robot_type = LaunchConfiguration('robot_type')
    load_gripper = LaunchConfiguration('load_gripper')
    franka_hand = LaunchConfiguration('franka_hand')
    robot_ip = LaunchConfiguration('robot_ip')
    use_fake_hardware = LaunchConfiguration('use_fake_hardware')
    arm_prefix = LaunchConfiguration('arm_prefix')
    fake_sensor_commands = LaunchConfiguration('fake_sensor_commands')

    # Include Gazebo launch and use its built-in RViz instance
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('franka_gazebo_bringup'),
                'launch',
                'visualize_franka_robot.launch.py'
            ])
        ),
        launch_arguments={
            'robot_type': robot_type,
            'load_gripper': load_gripper,
            'franka_hand': franka_hand,
        }.items()
    )

    # Include MoveIt move_group only, without its own RViz and controller duplication
    move_group_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('franka_fr3_moveit_config'),
                'launch',
                'move_group.launch.py'
            ])
        ),
        launch_arguments={
            'robot_ip': robot_ip,
            'load_gripper': load_gripper,
            'use_fake_hardware': use_fake_hardware,
            'arm_prefix': arm_prefix,
            'fake_sensor_commands': fake_sensor_commands,
        }.items()
    )

    return LaunchDescription([
        robot_type_arg,
        load_gripper_arg,
        franka_hand_arg,
        robot_ip_arg,
        use_fake_hardware_arg,
        arm_prefix_arg,
        fake_sensor_commands_arg,
        gazebo_launch,
        move_group_launch,
    ])