from ament_index_python.packages import get_package_share_directory
import os
import yaml

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetLaunchConfiguration,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.events import Shutdown
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile, ParameterValue
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)


# Every AICO2 platform this driver supports. Keep in sync with the 'paired'
# group in flexiv_description's config/robot_types.yaml.
AICO2_TYPES = [
    "AICO2-4",
    "AICO2-4E",
    "AICO2-4U",
    "AICO2-10",
    "AICO2-10E",
    "AICO2-10U",
]


def arm_prefix(side, robot_sn):
    """Build a link/joint name prefix, matching compute_arm_prefix in
    flexiv_description's flexiv_common.xacro: the separating underscore only
    appears when the part it separates is non-empty."""
    if side and robot_sn:
        return side + "_" + robot_sn + "_"
    if side or robot_sn:
        return side + robot_sn + "_"
    return ""


def load_yaml(package_name, file_path, replacements=None):
    path = os.path.join(get_package_share_directory(package_name), file_path)
    with open(path) as file:
        content = file.read()
    for placeholder, value in (replacements or {}).items():
        content = content.replace(placeholder, value)
    return yaml.safe_load(content)


def launch_setup(context):
    # Initialize Arguments
    # Empty means 'use the arm this platform carries'. flexiv_description derives
    # that from robot_type, so passing the tokens unconditionally would shadow it
    # and give an AICO2-10 platform Rizon4 arms.
    arm_type_str = LaunchConfiguration("arm_type").perform(context)
    arm_type_xacro_args = ""
    if arm_type_str:
        arm_type_right = {"Rizon4": "Rizon4R", "Rizon10": "Rizon10R"}.get(
            arm_type_str, arm_type_str
        )
        arm_type_xacro_args = (
            f" arm_type_left:={arm_type_str} arm_type_right:={arm_type_right}"
        )
    robot_sn_left = LaunchConfiguration("robot_sn_left")
    robot_sn_right = LaunchConfiguration("robot_sn_right")

    robot_sn_left_str = robot_sn_left.perform(context)
    robot_sn_right_str = robot_sn_right.perform(context)

    rdk_control_mode = LaunchConfiguration("rdk_control_mode")

    rdk_realtime_mode = LaunchConfiguration("rdk_realtime_mode")

    withhold_on_timeliness_failure = LaunchConfiguration(
        "withhold_on_timeliness_failure"
    )
    start_rviz = LaunchConfiguration("start_rviz")
    use_fake_hardware = LaunchConfiguration("use_fake_hardware")
    fake_sensor_commands = LaunchConfiguration("fake_sensor_commands")

    load_gripper_left = LaunchConfiguration("load_gripper_left")
    gripper_type_left = LaunchConfiguration("gripper_type_left")
    device_name_left = LaunchConfiguration("device_name_left")
    load_gripper_right = LaunchConfiguration("load_gripper_right")
    gripper_type_right = LaunchConfiguration("gripper_type_right")
    device_name_right = LaunchConfiguration("device_name_right")

    load_mounted_ft_sensor_left = LaunchConfiguration("load_mounted_ft_sensor_left")
    load_mounted_ft_sensor_right = LaunchConfiguration("load_mounted_ft_sensor_right")
    kinematics_params_file_left = LaunchConfiguration(
        "kinematics_params_file_left"
    ).perform(context)
    kinematics_params_file_right = LaunchConfiguration(
        "kinematics_params_file_right"
    ).perform(context)
    # Passing an empty path through would reach xacro.load_yaml('') and abort.
    kinematics_xacro_args = ""
    if kinematics_params_file_left:
        kinematics_xacro_args += (
            f" kinematics_parameters_file_left:={kinematics_params_file_left}"
        )
    if kinematics_params_file_right:
        kinematics_xacro_args += (
            f" kinematics_parameters_file_right:={kinematics_params_file_right}"
        )
    left_gripper_ready_gate_condition = PythonExpression(
        [
            "'",
            load_gripper_left,
            "'.lower() in ['true', '1'] and '",
            use_fake_hardware,
            "'.lower() not in ['true', '1']",
        ]
    )
    right_gripper_ready_gate_condition = PythonExpression(
        [
            "'",
            load_gripper_right,
            "'.lower() in ['true', '1'] and '",
            use_fake_hardware,
            "'.lower() not in ['true', '1']",
        ]
    )

    robot_type = LaunchConfiguration("robot_type")
    external_axis_prefix = LaunchConfiguration("external_axis_prefix")

    warehouse_sqlite_path = LaunchConfiguration("warehouse_sqlite_path")

    robot_type_str = robot_type.perform(context)
    external_axis_prefix_str = external_axis_prefix.perform(context)

    # Construct prefixes
    prefix_left_str = arm_prefix("left", robot_sn_left_str)

    prefix_right_str = arm_prefix("right", robot_sn_right_str)

    set_prefix_left = SetLaunchConfiguration(name="prefix_left", value=prefix_left_str)
    set_prefix_right = SetLaunchConfiguration(
        name="prefix_right", value=prefix_right_str
    )

    # External axis joints are named after the robot type lowercased with dashes
    # as underscores, e.g. AICO2-10E -> aico2_10e. The controller configs
    # read it as $(var external_axis_type).
    external_axis_type_str = robot_type_str.lower().replace("-", "_")
    set_external_axis_type = SetLaunchConfiguration(
        name="external_axis_type", value=external_axis_type_str
    )

    # Get URDF via xacro
    flexiv_urdf_xacro = PathJoinSubstitution(
        [FindPackageShare("flexiv_hardware"), "urdf", "flexiv.urdf.xacro"]
    )

    robot_description_content = ParameterValue(
        Command(
            [
                PathJoinSubstitution([FindExecutable(name="xacro")]),
                " ",
                flexiv_urdf_xacro,
                arm_type_xacro_args,
                " ",
                "robot_sn_left:=",
                robot_sn_left,
                " ",
                "robot_sn_right:=",
                robot_sn_right,
                " ",
                "load_gripper_left:=",
                load_gripper_left,
                " ",
                "gripper_type_left:=",
                gripper_type_left,
                " ",
                "load_gripper_right:=",
                load_gripper_right,
                " ",
                "gripper_type_right:=",
                gripper_type_right,
                " ",
                "load_mounted_ft_sensor_left:=",
                load_mounted_ft_sensor_left,
                " ",
                "load_mounted_ft_sensor_right:=",
                load_mounted_ft_sensor_right,
                " ",
                "ros2_control:=true ",
                "rdk_control_mode:=",
                rdk_control_mode,
                " ",
                "rdk_realtime_mode:=",
                rdk_realtime_mode,
                " ",
                "withhold_on_timeliness_failure:=",
                withhold_on_timeliness_failure,
                " ",
                PythonExpression(
                    [
                        "\"credentials_dir_left:='",
                        LaunchConfiguration("credentials_dir_left"),
                        "' \" if '",
                        LaunchConfiguration("credentials_dir_left"),
                        "' else ''",
                    ]
                ),
                PythonExpression(
                    [
                        "\"credentials_dir_right:='",
                        LaunchConfiguration("credentials_dir_right"),
                        "' \" if '",
                        LaunchConfiguration("credentials_dir_right"),
                        "' else ''",
                    ]
                ),
                "use_fake_hardware:=",
                use_fake_hardware,
                " ",
                "fake_sensor_commands:=",
                fake_sensor_commands,
                " ",
                "robot_type:=",
                robot_type,
                " ",
                "external_axis_prefix:=",
                external_axis_prefix,
                kinematics_xacro_args,
            ]
        ),
        value_type=str,
    )

    robot_description = {"robot_description": robot_description_content}

    # MoveIt configuration
    flexiv_srdf_xacro = PathJoinSubstitution(
        [FindPackageShare("flexiv_moveit_config"), "srdf", "aico2.srdf.xacro"]
    )

    robot_description_semantic_content = ParameterValue(
        Command(
            [
                PathJoinSubstitution([FindExecutable(name="xacro")]),
                " ",
                flexiv_srdf_xacro,
                " ",
                "robot_sn_left:=",
                robot_sn_left,
                " ",
                "robot_sn_right:=",
                robot_sn_right,
                " ",
                "load_gripper_left:=",
                load_gripper_left,
                " ",
                "load_gripper_right:=",
                load_gripper_right,
                " ",
                "gripper_type_left:=",
                gripper_type_left,
                " ",
                "gripper_type_right:=",
                gripper_type_right,
                " ",
                "load_mounted_ft_sensor_left:=",
                load_mounted_ft_sensor_left,
                " ",
                "load_mounted_ft_sensor_right:=",
                load_mounted_ft_sensor_right,
                " ",
                "robot_type:=",
                robot_type,
                " ",
                "external_axis_prefix:=",
                external_axis_prefix,
                arm_type_xacro_args,
            ]
        ),
        value_type=str,
    )
    robot_description_semantic = {
        "robot_description_semantic": robot_description_semantic_content
    }

    publish_robot_description_semantic = {"publish_robot_description_semantic": True}

    replacements = {
        "$(var prefix_left)": prefix_left_str,
        "$(var prefix_right)": prefix_right_str,
        "$(var external_axis_prefix)": external_axis_prefix_str,
        "$(var external_axis_type)": external_axis_type_str,
    }

    robot_description_kinematics = {
        "robot_description_kinematics": load_yaml(
            "flexiv_moveit_config", "config/dual_arm/kinematics_dual.yaml", replacements
        )
    }

    # Without planner_configs in ompl_planning.yaml, add MoveIt's default
    # planners the way MoveItConfigsBuilder does.
    planning_pipelines = {
        "planning_pipelines": ["ompl"],
        "default_planning_pipeline": "ompl",
        "ompl": {
            **load_yaml("flexiv_moveit_config", "config/ompl_planning.yaml"),
            **load_yaml("moveit_configs_utils", "default_configs/ompl_defaults.yaml"),
        },
    }

    # One file covers every AICO2 platform: the external axis joint names come
    # from $(var external_axis_type).
    moveit_controllers = load_yaml(
        "flexiv_moveit_config",
        "config/aico/aico2_moveit_controllers.yaml",
        replacements,
    )

    planning_scene_monitor_parameters = {
        "publish_planning_scene": True,
        "publish_geometry_updates": True,
        "publish_state_updates": True,
        "publish_transforms_updates": True,
    }

    # Both arms share joint_limits.yaml; the left copy is the base so its
    # default scaling factors are kept.
    joint_limits = load_yaml(
        "flexiv_moveit_config",
        "config/joint_limits.yaml",
        {"$(var prefix)": prefix_left_str},
    )
    joint_limits["joint_limits"].update(
        load_yaml(
            "flexiv_moveit_config",
            "config/joint_limits.yaml",
            {"$(var prefix)": prefix_right_str},
        )["joint_limits"]
    )
    joint_limits["joint_limits"].update(
        load_yaml(
            "flexiv_moveit_config", "config/aico/aico_joint_limits.yaml", replacements
        )["joint_limits"]
    )
    joint_limits_yaml = {"robot_description_planning": joint_limits}

    warehouse_ros_config = {
        "warehouse_plugin": "warehouse_ros_sqlite::DatabaseConnection",
        "warehouse_host": warehouse_sqlite_path,
    }

    # Start the actual move_group node/action server
    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            robot_description,
            robot_description_semantic,
            publish_robot_description_semantic,
            robot_description_kinematics,
            joint_limits_yaml,
            planning_pipelines,
            moveit_controllers,
            planning_scene_monitor_parameters,
            warehouse_ros_config,
        ],
    )

    # RViz with MoveIt configuration
    rviz_config_file = PathJoinSubstitution(
        [FindPackageShare("flexiv_moveit_config"), "rviz", "moveit.rviz"]
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2_moveit",
        output="log",
        arguments=["-d", rviz_config_file],
        parameters=[
            robot_description,
            robot_description_semantic,
            planning_pipelines,
            robot_description_kinematics,
            joint_limits_yaml,
            warehouse_ros_config,
        ],
        condition=IfCondition(start_rviz),
    )

    # Publish TF
    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="both",
        parameters=[robot_description],
    )

    # Robot controllers
    robot_controllers = PathJoinSubstitution(
        [FindPackageShare("flexiv_bringup"), "config", "aico2_controllers.yaml"]
    )

    # Run controller manager
    ros2_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[ParameterFile(robot_controllers, allow_substs=True)],
        output="both",
    )

    # Joint state publisher
    joint_state_publisher_node = Node(
        package="joint_state_publisher",
        executable="joint_state_publisher",
        name="joint_state_publisher",
        parameters=[
            {
                "source_list": [
                    "flexiv_dual_arm/joint_states",
                    "left_gripper_node/gripper_joint_states",
                    "right_gripper_node/gripper_joint_states",
                ],
                "rate": 30,
            }
        ],
    )

    # Run robot controller
    left_rizon_arm_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        parameters=[ParameterFile(robot_controllers, allow_substs=True)],
        arguments=[
            "left_rizon_arm_controller",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "60",
        ],
    )

    right_rizon_arm_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        parameters=[ParameterFile(robot_controllers, allow_substs=True)],
        arguments=[
            "right_rizon_arm_controller",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "60",
        ],
    )

    # Run joint state broadcaster
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        parameters=[ParameterFile(robot_controllers, allow_substs=True)],
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "60",
            "--controller-ros-args",
            "-r joint_states:=flexiv_dual_arm/joint_states",
        ],
    )

    # Run Flexiv robot states broadcaster
    flexiv_robot_states_broadcaster_left_spawner = Node(
        package="controller_manager",
        executable="spawner",
        parameters=[ParameterFile(robot_controllers, allow_substs=True)],
        arguments=[
            "flexiv_robot_states_broadcaster_left",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "60",
        ],
        condition=UnlessCondition(use_fake_hardware),
    )

    flexiv_robot_states_broadcaster_right_spawner = Node(
        package="controller_manager",
        executable="spawner",
        parameters=[ParameterFile(robot_controllers, allow_substs=True)],
        arguments=[
            "flexiv_robot_states_broadcaster_right",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "60",
        ],
        condition=UnlessCondition(use_fake_hardware),
    )

    load_gripper_left_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("flexiv_gripper"),
                    "launch",
                    "flexiv_gripper.launch.py",
                ]
            )
        ),
        launch_arguments={
            "robot_sn": robot_sn_left,
            "credentials_dir": LaunchConfiguration("credentials_dir_left"),
            "device_name": device_name_left,
            "gripper_node_name": "left_gripper_node",
            "use_lite_rdk": "true",
            "gripper_joint_names": [
                "[",
                LaunchConfiguration("prefix_left"),
                "finger_width_joint]",
            ],
        }.items(),
    )

    load_gripper_right_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("flexiv_gripper"),
                    "launch",
                    "flexiv_gripper.launch.py",
                ]
            )
        ),
        launch_arguments={
            "robot_sn": robot_sn_right,
            "credentials_dir": LaunchConfiguration("credentials_dir_right"),
            "device_name": device_name_right,
            "gripper_node_name": "right_gripper_node",
            "use_lite_rdk": "true",
            "gripper_joint_names": [
                "[",
                LaunchConfiguration("prefix_right"),
                "finger_width_joint]",
            ],
        }.items(),
    )

    left_gripper_ready_waiter = Node(
        package="flexiv_gripper",
        executable="wait_for_gripper_ready",
        name="wait_for_left_gripper_ready",
        parameters=[{"ready_topic": "/left_gripper_node/ready"}],
        output="screen",
        condition=IfCondition(left_gripper_ready_gate_condition),
    )

    right_gripper_ready_waiter = Node(
        package="flexiv_gripper",
        executable="wait_for_gripper_ready",
        name="wait_for_right_gripper_ready",
        parameters=[{"ready_topic": "/right_gripper_node/ready"}],
        output="screen",
        condition=IfCondition(right_gripper_ready_gate_condition),
    )

    def launch_controller_after_gripper_ready(controller_spawner, gripper_node_name):
        def handle_gripper_ready(event, context):
            if event.returncode == 0:
                return [controller_spawner]
            return [
                EmitEvent(
                    event=Shutdown(reason=f"{gripper_node_name} did not report ready")
                )
            ]

        return handle_gripper_ready

    # Run gpio controllers
    gpio_controller_left_spawner = Node(
        package="controller_manager",
        executable="spawner",
        parameters=[ParameterFile(robot_controllers, allow_substs=True)],
        arguments=[
            "gpio_controller_left",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "60",
        ],
        condition=UnlessCondition(use_fake_hardware),
    )
    gpio_controller_right_spawner = Node(
        package="controller_manager",
        executable="spawner",
        parameters=[ParameterFile(robot_controllers, allow_substs=True)],
        arguments=[
            "gpio_controller_right",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "60",
        ],
        condition=UnlessCondition(use_fake_hardware),
    )

    # Delay start of controllers after `joint_state_broadcaster`
    delay_left_controller_after_jsb = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[left_rizon_arm_controller_spawner],
        ),
        condition=UnlessCondition(left_gripper_ready_gate_condition),
    )

    delay_left_gripper_launch_after_joint_state_broadcaster_spawner = (
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=joint_state_broadcaster_spawner,
                on_exit=[load_gripper_left_launch, left_gripper_ready_waiter],
            ),
            condition=IfCondition(left_gripper_ready_gate_condition),
        )
    )

    delay_right_gripper_launch_after_joint_state_broadcaster_spawner = (
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=joint_state_broadcaster_spawner,
                on_exit=[load_gripper_right_launch],
            ),
            condition=IfCondition(right_gripper_ready_gate_condition),
        )
    )

    delay_left_controller_after_gripper_ready = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=left_gripper_ready_waiter,
            on_exit=launch_controller_after_gripper_ready(
                left_rizon_arm_controller_spawner, "left_gripper_node"
            ),
        ),
        condition=IfCondition(left_gripper_ready_gate_condition),
    )

    # Delay right controller start after left controller
    delay_right_controller_after_left_controller = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=left_rizon_arm_controller_spawner,
            on_exit=[right_rizon_arm_controller_spawner],
        ),
        condition=UnlessCondition(right_gripper_ready_gate_condition),
    )

    delay_right_gripper_ready_waiter_after_left_controller = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=left_rizon_arm_controller_spawner,
            on_exit=[right_gripper_ready_waiter],
        ),
        condition=IfCondition(right_gripper_ready_gate_condition),
    )

    delay_right_controller_after_gripper_ready = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=right_gripper_ready_waiter,
            on_exit=launch_controller_after_gripper_ready(
                right_rizon_arm_controller_spawner, "right_gripper_node"
            ),
        ),
        condition=IfCondition(right_gripper_ready_gate_condition),
    )

    # Start move_group and RViz once both arm controllers are up
    delay_moveit_after_right_controller = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=right_rizon_arm_controller_spawner,
            on_exit=[move_group_node, rviz_node],
        )
    )

    nodes = [
        set_prefix_left,
        set_prefix_right,
        set_external_axis_type,
        robot_state_publisher_node,
        ros2_control_node,
        joint_state_publisher_node,
        joint_state_broadcaster_spawner,
        flexiv_robot_states_broadcaster_left_spawner,
        flexiv_robot_states_broadcaster_right_spawner,
        gpio_controller_left_spawner,
        gpio_controller_right_spawner,
        delay_left_gripper_launch_after_joint_state_broadcaster_spawner,
        delay_right_gripper_launch_after_joint_state_broadcaster_spawner,
        delay_left_controller_after_jsb,
        delay_left_controller_after_gripper_ready,
        delay_right_controller_after_left_controller,
        delay_right_gripper_ready_waiter_after_left_controller,
        delay_right_controller_after_gripper_ready,
        delay_moveit_after_right_controller,
    ]

    return nodes


def generate_launch_description():
    declared_arguments = []

    declared_arguments.append(
        DeclareLaunchArgument(
            "arm_type",
            default_value="",
            description="Arm carried by the platform. Empty picks the arm the "
            "selected robot_type actually carries: Rizon4 for the AICO2-4 "
            "platforms, Rizon10 for the AICO2-10 ones.",
            choices=["", "Rizon4", "Rizon10"],
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "robot_sn_left",
            description="Serial number of the left robot.",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "robot_sn_right",
            description="Serial number of the right robot.",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "rdk_control_mode",
            default_value="joint_position",
            description="RDK control mode for the ROS 2 control joint position and velocity interfaces.",
            choices=["joint_position", "joint_impedance"],
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "rdk_realtime_mode",
            default_value="false",
            description="Use the real-time RDK modes for the joint position, velocity and Cartesian interfaces, streamed at the controller manager rate. Requires a low-latency host. Options: true, false",
            choices=["true", "false"],
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "credentials_dir_left",
            default_value="",
            description="Folder of the client credentials exported from the left robot, for a robot with secure connection enabled. Leave empty for an unsecured connection.",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "credentials_dir_right",
            default_value="",
            description="Folder of the client credentials exported from the right robot, for a robot with secure connection enabled. Leave empty for an unsecured connection.",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "withhold_on_timeliness_failure",
            default_value="true",
            description="With rdk_realtime_mode, withhold motion until the controller is restarted once real-time commands arrive late too often. false only warns and keeps streaming, as the RDK does. Options: true, false",
            choices=["true", "false"],
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "start_rviz",
            default_value="true",
            description="Start RViz automatically with the launch file",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "use_fake_hardware",
            default_value="false",
            description="Start robot with fake hardware mirroring command to its states.",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "fake_sensor_commands",
            default_value="false",
            description="Enable fake command interfaces for sensors used for simple simulations.",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "load_gripper_left",
            default_value="false",
            description="Flag to load the gripper selected by gripper_type_left as the end-effector of the left robot.",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "gripper_type_left",
            default_value="Grav",
            description="Type of the left gripper model, see flexiv_description/config/gripper_types.yaml",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "device_name_left",
            default_value="Flexiv-GN01",
            description="Full name of the left gripper to be controlled, can be found in Flexiv Elements -> Settings -> Device",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "load_gripper_right",
            default_value="false",
            description="Flag to load the gripper selected by gripper_type_right as the end-effector of the right robot.",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "gripper_type_right",
            default_value="Grav",
            description="Type of the right gripper model, see flexiv_description/config/gripper_types.yaml",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "device_name_right",
            default_value="Flexiv-GN01",
            description="Full name of the right gripper to be controlled, can be found in Flexiv Elements -> Settings -> Device",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "load_mounted_ft_sensor_left",
            default_value="false",
            description="Flag to load the mounted force torque sensor for the left robot. Only available for Rizon4, Rizon4R, Rizon10 and Rizon10R.",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "load_mounted_ft_sensor_right",
            default_value="false",
            description="Flag to load the mounted force torque sensor for the right robot. Only available for Rizon4, Rizon4R, Rizon10 and Rizon10R.",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "robot_type",
            default_value="AICO2-4",
            description="Type of the AICO2 platform.",
            choices=AICO2_TYPES,
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "external_axis_prefix",
            default_value="",
            description="Prefix for the external axis links and joints.",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "warehouse_sqlite_path",
            default_value=os.path.expanduser("~/.ros/warehouse_ros.sqlite"),
            description="Path to the warehouse database",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "kinematics_params_file_left",
            default_value="",
            description="Kinematics YAML file holding the left robot's measured parameters, as generated by flexiv_calibration. Defaults to the nominal values shipped in flexiv_description.",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "kinematics_params_file_right",
            default_value="",
            description="Kinematics YAML file holding the right robot's measured parameters, as generated by flexiv_calibration. Defaults to the nominal values shipped in flexiv_description.",
        )
    )

    return LaunchDescription(
        declared_arguments + [OpaqueFunction(function=launch_setup)]
    )
