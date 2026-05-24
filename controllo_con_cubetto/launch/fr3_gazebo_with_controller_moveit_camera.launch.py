import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, FindExecutable, Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

import yaml


def load_yaml(package_name, file_path):
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)

    try:
        with open(absolute_file_path, "r") as file:
            return yaml.safe_load(file)
    except EnvironmentError:
        return None


def load_yaml_absolute(absolute_file_path):
    try:
        with open(absolute_file_path, "r") as file:
            return yaml.safe_load(file)
    except EnvironmentError:
        return None


def generate_launch_description():
    controllo_share = get_package_share_directory("controllo_con_cubetto")

    load_gripper_name = "load_gripper"
    ee_id_name = "ee_id"
    robot_type_name = "robot_type"
    namespace_name = "namespace"
    arm_prefix_name = "arm_prefix"
    robot_ip_name = "robot_ip"
    use_fake_hardware_name = "use_fake_hardware"
    fake_sensor_commands_name = "fake_sensor_commands"
    launch_move_group_name = "launch_move_group"
    launch_moveit_rviz_name = "launch_moveit_rviz"
    gz_args_name = "gz_args"
    camera_parent_link_name = "camera_parent_link"
    camera_xyz_name = "camera_xyz"
    camera_rpy_name = "camera_rpy"

    load_gripper_launch_argument = DeclareLaunchArgument(
        load_gripper_name,
        default_value="false",
        description="true/false for activating the gripper",
    )
    ee_id_launch_argument = DeclareLaunchArgument(
        ee_id_name,
        default_value="franka_hand",
        description="End-effector id (see franka_description SRDF xacro)",
    )
    robot_type_launch_argument = DeclareLaunchArgument(
        robot_type_name,
        default_value="fr3",
        description="Robot model id passed to xacro",
    )
    namespace_launch_argument = DeclareLaunchArgument(
        namespace_name,
        default_value="",
        description="Namespace for the robot.",
    )
    arm_prefix_launch_argument = DeclareLaunchArgument(
        arm_prefix_name,
        default_value="",
        description="Optional arm prefix passed to xacro",
    )
    robot_ip_launch_argument = DeclareLaunchArgument(
        robot_ip_name,
        default_value="dont-care",
        description="Robot IP (placeholder for xacro when not using real FCI)",
    )
    use_fake_hardware_launch_argument = DeclareLaunchArgument(
        use_fake_hardware_name,
        default_value="false",
        description="Forwarded to URDF xacro (Gazebo sim typically false)",
    )
    fake_sensor_commands_launch_argument = DeclareLaunchArgument(
        fake_sensor_commands_name,
        default_value="false",
        description="Forwarded to URDF xacro",
    )
    launch_move_group_launch_argument = DeclareLaunchArgument(
        launch_move_group_name,
        default_value="true",
        description="Start MoveIt move_group after ros2_control controllers are spawned",
    )
    launch_moveit_rviz_launch_argument = DeclareLaunchArgument(
        launch_moveit_rviz_name,
        default_value="true",
        description="Start RViz with franka_fr3_moveit_config/rviz/moveit.rviz",
    )
    gz_args_launch_argument = DeclareLaunchArgument(
        gz_args_name,
        default_value="-r /ros2_ws/src/gz_worlds/my_world.sdf",
        description="Argomenti passati a gz sim (come my_franka_gazebo_moveit); es. percorso mondo custom",
    )
    camera_parent_link_launch_argument = DeclareLaunchArgument(
        camera_parent_link_name,
        default_value="fr3_link8",
        description="Robot link where camera_link is mounted.",
    )
    camera_xyz_launch_argument = DeclareLaunchArgument(
        camera_xyz_name,
        default_value="0.04 0 0.08",
        description="Camera position relative to camera_parent_link.",
    )
    camera_rpy_launch_argument = DeclareLaunchArgument(
        camera_rpy_name,
        default_value="0 -1.5708 2.3562",
        description="Camera orientation relative to camera_parent_link.",
    )

    namespace = LaunchConfiguration(namespace_name)
    load_gripper = LaunchConfiguration(load_gripper_name)
    ee_id = LaunchConfiguration(ee_id_name)
    robot_type = LaunchConfiguration(robot_type_name)
    arm_prefix = LaunchConfiguration(arm_prefix_name)
    robot_ip = LaunchConfiguration(robot_ip_name)
    use_fake_hardware = LaunchConfiguration(use_fake_hardware_name)
    fake_sensor_commands = LaunchConfiguration(fake_sensor_commands_name)
    launch_move_group = LaunchConfiguration(launch_move_group_name)
    launch_moveit_rviz = LaunchConfiguration(launch_moveit_rviz_name)
    gz_args = LaunchConfiguration(gz_args_name)
    camera_parent_link = LaunchConfiguration(camera_parent_link_name)
    camera_xyz = LaunchConfiguration(camera_xyz_name)
    camera_rpy = LaunchConfiguration(camera_rpy_name)

    franka_description_share = get_package_share_directory("franka_description")
    franka_fr3_moveit_config_share = get_package_share_directory("franka_fr3_moveit_config")

    urdf_xacro_file = os.path.join(
        controllo_share,
        "urdf",
        "fr3_gazebo_with_scene_camera.urdf.xacro",
    )
    srdf_xacro_file = os.path.join(
        franka_description_share,
        "robots",
        "fr3",
        "fr3.srdf.xacro",
    )

    robot_description_config = Command(
        [
            FindExecutable(name="xacro"),
            " ",
            urdf_xacro_file,
            " robot_type:=",
            robot_type,
            " hand:=",
            load_gripper,
            " ee_id:=",
            ee_id,
            " arm_prefix:=",
            arm_prefix,
            " robot_ip:=",
            robot_ip,
            " use_fake_hardware:=",
            use_fake_hardware,
            " fake_sensor_commands:=",
            fake_sensor_commands,
            " ros2_control:=true",
            " gazebo:=true",
            " camera_parent_link:=",
            camera_parent_link,
            " camera_xyz:='",
            camera_xyz,
            "' camera_rpy:='",
            camera_rpy,
            "'",
        ]
    )

    robot_description = {
        "robot_description": ParameterValue(robot_description_config, value_type=str)
    }

    robot_description_semantic_config = Command(
        [
            FindExecutable(name="xacro"),
            " ",
            srdf_xacro_file,
            " robot_type:=",
            robot_type,
            " hand:=",
            load_gripper,
            " ee_id:=",
            ee_id,
            " arm_prefix:=",
            arm_prefix,
        ]
    )

    robot_description_semantic = {
        "robot_description_semantic": ParameterValue(
            robot_description_semantic_config, value_type=str
        )
    }

    kinematics_yaml = load_yaml("franka_fr3_moveit_config", "config/kinematics.yaml")

    ompl_planning_pipeline_config = {
        "move_group": {
            "planning_plugin": "ompl_interface/OMPLPlanner",
            "request_adapters": (
                "default_planner_request_adapters/AddTimeOptimalParameterization "
                "default_planner_request_adapters/ResolveConstraintFrames "
                "default_planner_request_adapters/FixWorkspaceBounds "
                "default_planner_request_adapters/FixStartStateBounds "
                "default_planner_request_adapters/FixStartStateCollision "
                "default_planner_request_adapters/FixStartStatePathConstraints"
            ),
            "start_state_max_bounds_error": 0.1,
        }
    }
    ompl_planning_yaml = load_yaml("franka_fr3_moveit_config", "config/ompl_planning.yaml")
    ompl_planning_pipeline_config["move_group"].update(ompl_planning_yaml)

    moveit_controllers_yaml_path = os.path.join(
        controllo_share, "config", "moveit_ros_controllers_for_gazebo.yaml"
    )
    moveit_simple_controllers_yaml = load_yaml_absolute(moveit_controllers_yaml_path)
    moveit_controllers = {
        "moveit_simple_controller_manager": moveit_simple_controllers_yaml,
        "moveit_controller_manager": (
            "moveit_simple_controller_manager/MoveItSimpleControllerManager"
        ),
    }

    trajectory_execution = {
        "moveit_manage_controllers": False,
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
            "gz_args": gz_args,
        }.items(),
    )

    spawn = Node(
        package="ros_gz_sim",
        executable="create",
        namespace=namespace,
        arguments=["-topic", "/robot_description"],
        output="screen",
    )

    rviz_franka_file = os.path.join(
        get_package_share_directory("franka_description"),
        "rviz",
        "visualize_franka.rviz",
    )

    rviz_moveit_file = os.path.join(franka_fr3_moveit_config_share, "rviz", "moveit.rviz")

    rviz_franka = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2_franka_description",
        namespace=namespace,
        arguments=["--display-config", rviz_franka_file, "-f", "world"],
        output="screen",
        parameters=[{"use_sim_time": True}],
        condition=UnlessCondition(launch_moveit_rviz),
    )

    rviz_moveit = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2_moveit",
        namespace=namespace,
        arguments=["-d", rviz_moveit_file],
        output="log",
        parameters=[
            robot_description,
            robot_description_semantic,
            ompl_planning_pipeline_config,
            kinematics_yaml,
            {"use_sim_time": True},
        ],
        condition=IfCondition(launch_moveit_rviz),
    )

    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/camera@sensor_msgs/msg/Image@ignition.msgs.Image",
            "/camera_info@sensor_msgs/msg/CameraInfo@ignition.msgs.CameraInfo",
        ],
        remappings=[
            ("/camera", "/camera/image_raw"),
            ("/camera_info", "/camera/camera_info"),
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

    joint_trajectory_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_trajectory_controller",
            "--controller-manager",
            "/controller_manager",
        ],
        output="screen",
    )

    move_group_node = Node(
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
        condition=IfCondition(launch_move_group),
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
                joint_trajectory_controller_spawner,
            ],
        )
    )

    return LaunchDescription(
        [
            load_gripper_launch_argument,
            ee_id_launch_argument,
            robot_type_launch_argument,
            namespace_launch_argument,
            arm_prefix_launch_argument,
            robot_ip_launch_argument,
            use_fake_hardware_launch_argument,
            fake_sensor_commands_launch_argument,
            launch_move_group_launch_argument,
            launch_moveit_rviz_launch_argument,
            gz_args_launch_argument,
            camera_parent_link_launch_argument,
            camera_xyz_launch_argument,
            camera_rpy_launch_argument,
            gazebo_empty_world,
            robot_state_publisher,
            spawn,
            bridge,
            rviz_franka,
            rviz_moveit,
            move_group_node,
            delayed_jsb,
            delayed_controllers,
        ]
    )
