import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    FindExecutable,
    Command,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

import yaml


def load_yaml(package_name, file_path):
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)

    try:
        with open(absolute_file_path, "r") as file:
            return yaml.safe_load(file)
    except EnvironmentError:
        return None


def generate_launch_description():
    load_gripper_name = "load_gripper"
    ee_id_name = "ee_id"
    namespace_name = "namespace"

    load_gripper_launch_argument = DeclareLaunchArgument(
        load_gripper_name,
        default_value="false",
        description="Whether to load the gripper (true or false)",
    )
    ee_id_launch_argument = DeclareLaunchArgument(
        ee_id_name,
        default_value="franka_hand",
        description="The end-effector id to use",
    )
    namespace_launch_argument = DeclareLaunchArgument(
        namespace_name,
        default_value="",
        description="Namespace for the robot.",
    )

    load_gripper = LaunchConfiguration(load_gripper_name)
    ee_id = LaunchConfiguration(ee_id_name)
    namespace = LaunchConfiguration(namespace_name)

    # Get package directories
    franka_description_share = get_package_share_directory("franka_description")
    franka_fr3_moveit_config_share = get_package_share_directory("franka_fr3_moveit_config")

    # Robot description from URDF xacro
    urdf_xacro_file = os.path.join(
        franka_description_share,
        "robots",
        "fr3",
        "fr3.urdf.xacro",
    )

    robot_description_config = Command(
        [
            FindExecutable(name="xacro"),
            " ",
            urdf_xacro_file,
            " hand:=",
            load_gripper,
            " robot_ip:=",
            "dont-care",
            " ee_id:=",
            ee_id,
            " use_fake_hardware:=",
            "true",
            " fake_sensor_commands:=",
            "false",
            " ros2_control:=",
            "true",
            " gazebo:=",
            "true",
        ]
    )

    robot_description = {
        "robot_description": ParameterValue(robot_description_config, value_type=str)
    }

    # Robot description semantic from SRDF xacro
    srdf_xacro_file = os.path.join(
        franka_description_share,
        "robots",
        "fr3",
        "fr3.srdf.xacro",
    )

    robot_description_semantic_config = Command(
        [
            FindExecutable(name="xacro"),
            " ",
            srdf_xacro_file,
            " hand:=",
            load_gripper,
            " ee_id:=",
            ee_id,
        ]
    )

    robot_description_semantic = {
        "robot_description_semantic": ParameterValue(
            robot_description_semantic_config, value_type=str
        )
    }

    # Load kinematics
    kinematics_yaml = load_yaml("franka_fr3_moveit_config", "config/kinematics.yaml")

    # Load planning pipeline config (OMPL)
    ompl_planning_pipeline_config = {
        "move_group": {
            "planning_plugin": "ompl_interface/OMPLPlanner",
            "request_adapters": "default_planner_request_adapters/AddTimeOptimalParameterization "
            "default_planner_request_adapters/ResolveConstraintFrames "
            "default_planner_request_adapters/FixWorkspaceBounds "
            "default_planner_request_adapters/FixStartStateBounds "
            "default_planner_request_adapters/FixStartStateCollision "
            "default_planner_request_adapters/FixStartStatePathConstraints",
            "start_state_max_bounds_error": 0.1,
        }
    }
    ompl_planning_yaml = load_yaml("franka_fr3_moveit_config", "config/ompl_planning.yaml")
    ompl_planning_pipeline_config["move_group"].update(ompl_planning_yaml)

    # Load controllers configuration
    moveit_simple_controllers_yaml = load_yaml(
        "franka_fr3_moveit_config", "config/fr3_controllers.yaml"
    )
    moveit_controllers = {
        "moveit_simple_controller_manager": moveit_simple_controllers_yaml,
        "moveit_controller_manager": "moveit_simple_controller_manager/MoveItSimpleControllerManager",
    }

    trajectory_execution = {
        "moveit_manage_controllers": True,
        "trajectory_execution.allowed_execution_duration_scaling": 1.2,
        "trajectory_execution.allowed_goal_duration_margin": 0.5,
        "trajectory_execution.allowed_start_tolerance": 0.01,
    }

    planning_scene_monitor_parameters = {
        "publish_planning_scene": True,
        "publish_geometry_updates": True,
        "publish_state_updates": True,
        "publish_transforms_updates": True,
    }

    # Robot state publisher
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        namespace=namespace,
        output="both",
        parameters=[robot_description, {"use_sim_time": True}],
    )

    # Gazebo launch
    os.environ["GZ_SIM_RESOURCE_PATH"] = os.path.dirname(
        get_package_share_directory("franka_description")
    )

    pkg_ros_gz_sim = get_package_share_directory("ros_gz_sim")
    gazebo_empty_world = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, "launch", "gz_sim.launch.py")
        ),
        launch_arguments={
            "gz_args": "-r /ros2_ws/src/gz_worlds/my_world.sdf",
        }.items(),
    )

    # Spawn robot into Gazebo
    spawn = Node(
        package="ros_gz_sim",
        executable="create",
        namespace=namespace,
        arguments=["-topic", "/robot_description"],
        output="screen",
    )

    # RViz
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
            robot_description,
            robot_description_semantic,
            kinematics_yaml,
            ompl_planning_pipeline_config,
            {"use_sim_time": True},
        ],
    )

    # Bridge cameras from Gazebo to ROS
    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/camera/image_raw@sensor_msgs/msg/Image@ignition.msgs.Image",
            "/camera/camera_info@sensor_msgs/msg/CameraInfo@ignition.msgs.CameraInfo",
        ],
        output="screen",
    )

    # Load joint state broadcaster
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

    # Load forward position controller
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

    # MoveIt move group node
    run_move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        namespace=namespace,
        output="screen",
        parameters=[
            robot_description,
            robot_description_semantic,
            kinematics_yaml,
            ompl_planning_pipeline_config,
            trajectory_execution,
            moveit_controllers,
            planning_scene_monitor_parameters,
            {"use_sim_time": True},
        ],
    )

    # My own controller node
    load_joint_pos_ctrl = Node(
        package="controllo_con_cubetto",
        executable="my_own_controller",
        output="screen",
        parameters=[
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
                run_move_group_node,
            ],
        )
    )

    return LaunchDescription(
        [
            load_gripper_launch_argument,
            ee_id_launch_argument,
            namespace_launch_argument,
            gazebo_empty_world,
            robot_state_publisher,
            spawn,
            bridge,
            rviz,
            delayed_jsb,
            delayed_controllers,
        ]
    )
