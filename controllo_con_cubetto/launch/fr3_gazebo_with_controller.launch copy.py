import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, FindExecutable, Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

import xacro
import yaml


def load_yaml(package_name, file_path):
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)

    try:
        with open(absolute_file_path, 'r') as file:
            return yaml.safe_load(file)
    except EnvironmentError:
        return None


def generate_launch_description():
    load_gripper_name = "load_gripper"
    franka_hand_name = "franka_hand"
    robot_type_name = "robot_type"
    namespace_name = "namespace"

    load_gripper_launch_argument = DeclareLaunchArgument(
        load_gripper_name,
        default_value="false",
        description="true/false for activating the gripper",
    )
    franka_hand_launch_argument = DeclareLaunchArgument(
        franka_hand_name,
        default_value="franka_hand",
        description="Default value: franka_hand",
    )
    robot_type_launch_argument = DeclareLaunchArgument(
        robot_type_name,
        default_value="fr3",
        description="Available values: fr3, fp3 and fer",
    )
    namespace_launch_argument = DeclareLaunchArgument(
        namespace_name,
        default_value="",
        description="Namespace for the robot.",
    )

    namespace = LaunchConfiguration(namespace_name)

    # ---------------------------------------------------------------------
    # Valori fissi che stai già usando
    # ---------------------------------------------------------------------
    robot_type_str = "fr3"
    load_gripper_str = "false"
    franka_hand_str = "franka_hand"

    franka_description_share = get_package_share_directory("franka_description")
    franka_fr3_moveit_config_share = get_package_share_directory("franka_fr3_moveit_config")

    urdf_xacro_file = os.path.join(
        franka_description_share,
        "robots",
        "fr3",
        "fr3.urdf.xacro",
    )
    srdf_xacro_file = os.path.join(
        franka_description_share,
        "robots",
        "fr3",
        "fr3.srdf.xacro",
    )
    kinematics_yaml_file = os.path.join(
        franka_fr3_moveit_config_share,
        "config",
        "kinematics.yaml",
    )

    # ---------------------------------------------------------------------
    # Robot description per Gazebo / robot_state_publisher
    # ---------------------------------------------------------------------
    robot_description_config = xacro.process_file(
        urdf_xacro_file,
        mappings={
            "robot_type": robot_type_str,
            "hand": load_gripper_str,
            "ros2_control": "true",
            "gazebo": "true",
            "ee_id": franka_hand_str,
        },
    )

    robot_description = {
        "robot_description": robot_description_config.toxml()
    }

    # ---------------------------------------------------------------------
    # MoveIt config costruita nel modo corretto con MoveItConfigsBuilder
    # ---------------------------------------------------------------------
    moveit_config = (
        MoveItConfigsBuilder(
            robot_name="fr3",
            package_name="franka_fr3_moveit_config",
        )
        .robot_description(
            file_path=urdf_xacro_file,
            mappings={
                "robot_type": robot_type_str,
                "hand": load_gripper_str,
                "ros2_control": "true",
                "gazebo": "true",
                "ee_id": franka_hand_str,
            },
        )
        .robot_description_semantic(
            file_path=srdf_xacro_file,
            mappings={
                "robot_type": robot_type_str,
                "hand": load_gripper_str,
                "ee_id": franka_hand_str,
            },
        )
        .robot_description_kinematics(
            file_path=kinematics_yaml_file,
        )
        .planning_pipelines(
            default_planning_pipeline="ompl",
            pipelines=["ompl"],
            load_all=False,
        )
        .to_moveit_configs()
    )

    moveit_params = moveit_config.to_dict()

    # Parametri opzionali per richieste di planning
    plan_request_params = {
        "plan_request_params": {
            "planning_attempts": 1,
            "planning_pipeline": "ompl",
            "planner_id": "RRTConnectkConfigDefault",
            "max_velocity_scaling_factor": 1.0,
            "max_acceleration_scaling_factor": 1.0,
            "planning_time": 1.0,
        }
    }

    # ---------------------------------------------------------------------
    # Nodes
    # ---------------------------------------------------------------------
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="both",
        parameters=[
            robot_description,
            {"use_sim_time": True},
        ],
    )

    os.environ["GZ_SIM_RESOURCE_PATH"] = os.path.dirname(
        get_package_share_directory("franka_description")
    )

    pkg_ros_gz_sim = get_package_share_directory("ros_gz_sim")
    gazebo_empty_world = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, "launch", "gz_sim.launch.py")
        ),
        launch_arguments={
            "gz_args": "-r /ros2_ws/gz_worlds/my_world.sdf",
        }.items(),
    )

    spawn = Node(
        package="ros_gz_sim",
        executable="create",
        namespace=namespace,
        arguments=["-topic", "/robot_description"],
        output="screen",
    )

    rviz_file = os.path.join(
        get_package_share_directory("franka_description"),
        "rviz",
        "visualize_franka.rviz",
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        namespace=namespace,
        arguments=["--display-config", rviz_file, "-f", "world"],
        output="screen",
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.planning_pipelines,
            {"use_sim_time": True},
        ],
    )

    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/camera/image_raw@sensor_msgs/msg/Image@ignition.msgs.Image",
            "/camera/camera_info@sensor_msgs/msg/CameraInfo@ignition.msgs.CameraInfo",
        ],
        output="screen",
    )

    load_joint_state_broadcaster = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager",
            "/controller_manager",
        ],
        output="screen",
    )

    forward_position_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "forward_position_controller",
            "--controller-manager",
            "/controller_manager",
        ],
        output="screen",
    )

    load_joint_pos_ctrl = Node(
        package="controllo_con_cubetto",
        executable="my_own_controller",
        output="screen",
        parameters=[
            moveit_params,
            plan_request_params,
            {"use_sim_time": True},
        ],
    )

    delayed_jsb = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn,
            on_exit=[load_joint_state_broadcaster],
        )
    )

    delayed_controllers = RegisterEventHandler(
        OnProcessExit(
            target_action=load_joint_state_broadcaster,
            on_exit=[
                forward_position_controller_spawner,
                load_joint_pos_ctrl,
            ],
        )
    )

    return LaunchDescription([
        load_gripper_launch_argument,
        franka_hand_launch_argument,
        robot_type_launch_argument,
        namespace_launch_argument,
        gazebo_empty_world,
        robot_state_publisher,
        spawn,
        bridge,
        rviz,
        delayed_jsb,
        delayed_controllers,
    ])
