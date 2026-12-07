import os
import yaml
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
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
    EnvironmentVariable,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)


def load_yaml(package_name, file_path, replacements=None):
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)

    try:
        with open(absolute_file_path, "r") as file:
            yaml_content = file.read()

        if replacements:
            for placeholder, replacement in replacements.items():
                yaml_content = yaml_content.replace(placeholder, replacement)

        return yaml.safe_load(yaml_content)
    except (
        EnvironmentError
    ):  # parent of IOError, OSError *and* WindowsError where available
        return None


def launch_setup(context):
    # Initialize Arguments
    robot_type = LaunchConfiguration("robot_type")
    robot_sn = LaunchConfiguration("robot_sn")
    robot_sn_str = robot_sn.perform(context)
    robot_type_str = robot_type.perform(context)
    dual_arm_robot_types = [
        "Enlight-LL",
        "MICO-Core",
        "MICO-Plus",
        "MICO-Ultra-D",
        "MICO-Ultra-O",
    ]
    pan_tilt_robot_types = ["MICO-Plus", "MICO-Ultra-D", "MICO-Ultra-O"]
    is_dual = robot_type_str in dual_arm_robot_types
    rdk_control_mode = LaunchConfiguration("rdk_control_mode")
    rdk_realtime_mode = LaunchConfiguration("rdk_realtime_mode")
    withhold_on_timeliness_failure = LaunchConfiguration(
        "withhold_on_timeliness_failure"
    )
    start_rviz = LaunchConfiguration("start_rviz")
    load_gripper = LaunchConfiguration("load_gripper")
    gripper_type = LaunchConfiguration("gripper_type")
    device_name = LaunchConfiguration("device_name")
    device_name_left = LaunchConfiguration("device_name_left")
    device_name_right = LaunchConfiguration("device_name_right")
    robot_controller = LaunchConfiguration("robot_controller")
    rdk_install_prefix = LaunchConfiguration("rdk_install_prefix")
    load_mounted_ft_sensor = LaunchConfiguration("load_mounted_ft_sensor")
    use_fake_hardware = LaunchConfiguration("use_fake_hardware")
    fake_sensor_commands = LaunchConfiguration("fake_sensor_commands")
    warehouse_sqlite_path = LaunchConfiguration("warehouse_sqlite_path")
    start_servo = LaunchConfiguration("start_servo")
    kinematics_params_file = LaunchConfiguration("kinematics_params_file").perform(
        context
    )
    # Passing an empty path through would reach xacro.load_yaml('') and abort.
    kinematics_xacro_arg = (
        f" kinematics_parameters_file:={kinematics_params_file}"
        if kinematics_params_file
        else ""
    )
    gripper_ready_gate_condition = PythonExpression(
        [
            "'",
            load_gripper,
            "'.lower() in ['true', '1'] and '",
            use_fake_hardware,
            "'.lower() not in ['true', '1']",
        ]
    )

    # Get URDF via xacro
    flexiv_urdf_xacro = PathJoinSubstitution(
        [FindPackageShare("flexiv_hardware"), "urdf", "flexiv.urdf.xacro"]
    )

    # Get URDF via xacro
    robot_description_content = ParameterValue(
        Command(
            [
                PathJoinSubstitution([FindExecutable(name="xacro")]),
                " ",
                flexiv_urdf_xacro,
                " ",
                "robot_sn:=",
                robot_sn,
                " ",
                "robot_type:=",
                robot_type,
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
                "load_gripper:=",
                load_gripper,
                " ",
                "gripper_type:=",
                gripper_type,
                " ",
                "load_mounted_ft_sensor:=",
                load_mounted_ft_sensor,
                " ",
                "use_fake_hardware:=",
                use_fake_hardware,
                " ",
                "fake_sensor_commands:=",
                fake_sensor_commands,
                kinematics_xacro_arg,
            ]
        ),
        value_type=str,
    )
    robot_description = {"robot_description": robot_description_content}

    # MoveIt configuration
    flexiv_srdf_xacro = PathJoinSubstitution(
        [FindPackageShare("flexiv_moveit_config"), "srdf", "flexiv.srdf.xacro"]
    )

    robot_description_semantic_content = ParameterValue(
        Command(
            [
                PathJoinSubstitution([FindExecutable(name="xacro")]),
                " ",
                flexiv_srdf_xacro,
                " ",
                "robot_sn:=",
                robot_sn,
                " ",
                "robot_type:=",
                robot_type,
                " ",
                "load_gripper:=",
                load_gripper,
                " ",
                "gripper_type:=",
                gripper_type,
                " ",
                "load_mounted_ft_sensor:=",
                load_mounted_ft_sensor,
            ]
        ),
        value_type=str,
    )
    robot_description_semantic = {
        "robot_description_semantic": robot_description_semantic_content
    }

    publish_robot_description_semantic = {"publish_robot_description_semantic": True}

    replacements = {"$(var robot_sn)": robot_sn_str}

    robot_description_kinematics_yaml = load_yaml(
        "flexiv_moveit_config", "config/kinematics.yaml", replacements
    )
    robot_description_kinematics = {
        "robot_description_kinematics": robot_description_kinematics_yaml
    }

    # Planning Configuration. The planner configs are MoveIt's defaults, as
    # MoveItConfigsBuilder adds them.
    planning_pipelines = {
        "planning_pipelines": ["ompl"],
        "default_planning_pipeline": "ompl",
        "ompl": {
            **load_yaml("flexiv_moveit_config", "config/ompl_planning.yaml"),
            **load_yaml("moveit_configs_utils", "default_configs/ompl_defaults.yaml"),
        },
    }

    # Trajectory Execution Configuration.
    if robot_type_str in pan_tilt_robot_types:
        moveit_controllers_file = "config/moveit_controllers_mico.yaml"
    elif is_dual:
        moveit_controllers_file = "config/moveit_controllers_dual.yaml"
    else:
        moveit_controllers_file = "config/moveit_controllers.yaml"
    moveit_controllers = load_yaml(
        "flexiv_moveit_config", moveit_controllers_file, replacements
    )

    planning_scene_monitor_parameters = {
        "publish_planning_scene": True,
        "publish_geometry_updates": True,
        "publish_state_updates": True,
        "publish_transforms_updates": True,
    }

    joint_limits_yaml = {
        "robot_description_planning": load_yaml(
            "flexiv_moveit_config", "config/joint_limits.yaml", replacements
        )
    }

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

    # Robot controllers — select by topology (must match moveit_controllers selection above).
    if robot_type_str in pan_tilt_robot_types:
        controllers_file = "flexiv_mico_controllers.yaml"
    elif is_dual:
        controllers_file = "flexiv_dual_controllers.yaml"
    else:
        controllers_file = "flexiv_controllers.yaml"
    robot_controllers = PathJoinSubstitution(
        [FindPackageShare("flexiv_bringup"), "config", controllers_file]
    )

    # Each arm is a separate RDK joint group, so a dual-arm robot runs one trajectory
    # controller per arm (plus one for the MICO-Plus / MICO-Ultra torso), each accepting
    # and preempting goals independently.
    if robot_type_str in pan_tilt_robot_types:
        default_robot_controllers = [
            "left_flexiv_arm_controller",
            "right_flexiv_arm_controller",
            "flexiv_torso_controller",
        ]
    elif is_dual:
        default_robot_controllers = [
            "left_flexiv_arm_controller",
            "right_flexiv_arm_controller",
        ]
    else:
        default_robot_controllers = ["flexiv_arm_controller"]

    robot_controller_str = robot_controller.perform(context)
    robot_controller_names = (
        [name.strip() for name in robot_controller_str.split(",") if name.strip()]
        if robot_controller_str
        else default_robot_controllers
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
                    "flexiv_arm/joint_states",
                    "flexiv_gripper_node/gripper_joint_states",
                    "left_flexiv_gripper_node/gripper_joint_states",
                    "right_flexiv_gripper_node/gripper_joint_states",
                ],
                "rate": 30,
            }
        ],
    )

    # Run robot controller
    robot_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        parameters=[ParameterFile(robot_controllers, allow_substs=True)],
        arguments=[
            *robot_controller_names,
            *(["--activate-as-group"] if len(robot_controller_names) > 1 else []),
        ],
    )

    # Run joint state broadcaster
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        parameters=[ParameterFile(robot_controllers, allow_substs=True)],
        arguments=[
            "joint_state_broadcaster",
            "--controller-ros-args",
            "-r joint_states:=flexiv_arm/joint_states",
        ],
    )

    # Run Flexiv robot states broadcaster(s). Single-arm robots publish one; dual-arm robots
    # publish one per arm (left_<sn> / right_<sn>), matching the selected controllers yaml.
    robot_states_broadcaster_spawners = []
    if is_dual:
        robot_states_broadcaster_spawners.append(
            Node(
                package="controller_manager",
                executable="spawner",
                parameters=[ParameterFile(robot_controllers, allow_substs=True)],
                arguments=["left_flexiv_robot_states_broadcaster"],
                condition=UnlessCondition(use_fake_hardware),
            )
        )
        robot_states_broadcaster_spawners.append(
            Node(
                package="controller_manager",
                executable="spawner",
                parameters=[ParameterFile(robot_controllers, allow_substs=True)],
                arguments=["right_flexiv_robot_states_broadcaster"],
                condition=UnlessCondition(use_fake_hardware),
            )
        )
    else:
        robot_states_broadcaster_spawners.append(
            Node(
                package="controller_manager",
                executable="spawner",
                parameters=[ParameterFile(robot_controllers, allow_substs=True)],
                arguments=["flexiv_robot_states_broadcaster"],
                condition=UnlessCondition(use_fake_hardware),
            )
        )

    # ---- Gripper launch + readiness gating (mirrors flexiv.launch.py) ----
    # Grippers run only on real hardware (gripper_ready_gate_condition). Single-arm robots run one
    # gripper node; dual-arm robots run one per arm group (ARM_1 = left, ARM_2 = right).
    def gripper_launch(node_name, name, joint_group=None, gripper_joint_names=None):
        args = {
            "gripper_node_name": node_name,
            "robot_sn": robot_sn,
            "device_name": name,
            "use_fake_hardware": use_fake_hardware,
            "rdk_install_prefix": rdk_install_prefix,
        }
        if joint_group is not None:
            args["joint_group"] = joint_group
        if gripper_joint_names is not None:
            args["gripper_joint_names"] = gripper_joint_names
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution(
                    [
                        FindPackageShare("flexiv_gripper"),
                        "launch",
                        "flexiv_gripper.launch.py",
                    ]
                )
            ),
            launch_arguments=args.items(),
            condition=IfCondition(gripper_ready_gate_condition),
        )

    def gripper_ready_waiter_node(node_name, topic):
        return Node(
            package="flexiv_gripper",
            executable="wait_for_gripper_ready",
            name=node_name,
            parameters=[{"ready_topic": topic}],
            output="screen",
            condition=IfCondition(gripper_ready_gate_condition),
        )

    def launch_robot_controller_after_gripper_ready(event, context):
        if event.returncode == 0:
            return [robot_controller_spawner]
        return [EmitEvent(event=Shutdown(reason="flexiv gripper did not report ready"))]

    # Nodes added directly, and the event handlers that sequence the gripper(s) -> controller.
    gripper_nodes = []
    gripper_event_handlers = []
    if is_dual:
        load_gripper_launch_left = gripper_launch(
            "left_flexiv_gripper_node",
            device_name_left,
            "ARM_1",
            gripper_joint_names=["[left_", robot_sn, "_finger_width_joint]"],
        )
        load_gripper_launch_right = gripper_launch(
            "right_flexiv_gripper_node",
            device_name_right,
            "ARM_2",
            gripper_joint_names=["[right_", robot_sn, "_finger_width_joint]"],
        )
        left_gripper_ready_waiter = gripper_ready_waiter_node(
            "wait_for_left_gripper_ready", "/left_flexiv_gripper_node/ready"
        )
        right_gripper_ready_waiter = gripper_ready_waiter_node(
            "wait_for_right_gripper_ready", "/right_flexiv_gripper_node/ready"
        )

        def launch_right_waiter_after_left_ready(event, context):
            if event.returncode == 0:
                return [right_gripper_ready_waiter]
            return [
                EmitEvent(
                    event=Shutdown(
                        reason="left_flexiv_gripper_node did not report ready"
                    )
                )
            ]

        gripper_nodes = [left_gripper_ready_waiter]
        gripper_event_handlers = [
            RegisterEventHandler(
                event_handler=OnProcessExit(
                    target_action=joint_state_broadcaster_spawner,
                    on_exit=[load_gripper_launch_left, load_gripper_launch_right],
                ),
                condition=IfCondition(gripper_ready_gate_condition),
            ),
            RegisterEventHandler(
                event_handler=OnProcessExit(
                    target_action=left_gripper_ready_waiter,
                    on_exit=launch_right_waiter_after_left_ready,
                ),
                condition=IfCondition(gripper_ready_gate_condition),
            ),
            RegisterEventHandler(
                event_handler=OnProcessExit(
                    target_action=right_gripper_ready_waiter,
                    on_exit=launch_robot_controller_after_gripper_ready,
                ),
                condition=IfCondition(gripper_ready_gate_condition),
            ),
        ]
    else:
        load_gripper_launch = gripper_launch(
            "flexiv_gripper_node",
            device_name,
            gripper_joint_names=["[", robot_sn, "_finger_width_joint]"],
        )
        gripper_ready_waiter = gripper_ready_waiter_node(
            "wait_for_gripper_ready", "/flexiv_gripper_node/ready"
        )
        gripper_nodes = [gripper_ready_waiter]
        gripper_event_handlers = [
            RegisterEventHandler(
                event_handler=OnProcessExit(
                    target_action=joint_state_broadcaster_spawner,
                    on_exit=[load_gripper_launch],
                ),
                condition=IfCondition(gripper_ready_gate_condition),
            ),
            RegisterEventHandler(
                event_handler=OnProcessExit(
                    target_action=gripper_ready_waiter,
                    on_exit=launch_robot_controller_after_gripper_ready,
                ),
                condition=IfCondition(gripper_ready_gate_condition),
            ),
        ]

    # Servo node for realtime control
    servo_yaml = load_yaml(
        "flexiv_moveit_config",
        "config/moveit_servo_config.yaml",
        replacements,
    )
    servo_params = {"moveit_servo": servo_yaml}
    servo_node = Node(
        package="moveit_servo",
        condition=IfCondition(start_servo),
        executable="servo_node",
        parameters=[
            servo_params,
            robot_description,
            robot_description_semantic,
            robot_description_kinematics,
            joint_limits_yaml,
        ],
        output="screen",
    )

    # Run gpio controller
    gpio_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        parameters=[ParameterFile(robot_controllers, allow_substs=True)],
        arguments=["gpio_controller"],
        condition=UnlessCondition(use_fake_hardware),
    )

    # When no gripper is loaded, start the robot controller right after joint_state_broadcaster.
    # (With a gripper, the gripper_event_handlers chain starts the controller once grippers ready.)
    delay_robot_controller_spawner_after_joint_state_broadcaster_spawner = (
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=joint_state_broadcaster_spawner,
                on_exit=[robot_controller_spawner],
            ),
            condition=UnlessCondition(gripper_ready_gate_condition),
        )
    )

    # Delay move_group start after `robot_controller_spawner`
    delay_move_group_after_robot_controller_spawner = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=robot_controller_spawner,
            on_exit=[move_group_node],
        )
    )

    # Delay rviz start after `robot_controller_spawner`
    delay_rviz_after_robot_controller_spawner = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=robot_controller_spawner,
            on_exit=[rviz_node],
        )
    )

    # MICO-Ultra mobile base alert
    mico_ultra_alert = LogInfo(
        msg=(
            "MICO-Ultra mobile base is NOT supported in ros2_control. "
            "The arms and pan-tilt torso are controllable; the mobile base is not "
            "driven by this stack."
        ),
        condition=IfCondition(
            PythonExpression(["'", robot_type, "' in ('MICO-Ultra-D', 'MICO-Ultra-O')"])
        ),
    )

    nodes = [
        mico_ultra_alert,
        ros2_control_node,
        joint_state_publisher_node,
        robot_state_publisher_node,
        joint_state_broadcaster_spawner,
        *robot_states_broadcaster_spawners,
        gpio_controller_spawner,
        servo_node,
        *gripper_nodes,
        *gripper_event_handlers,
        delay_robot_controller_spawner_after_joint_state_broadcaster_spawner,
        delay_move_group_after_robot_controller_spawner,
        delay_rviz_after_robot_controller_spawner,
    ]

    return nodes


def generate_launch_description():
    # Declare command-line arguments
    declared_arguments = []
    robot_types = [
        "Enlight-L",
        "Enlight-LL",
        "MICO-Core",
        "MICO-Plus",
        "MICO-Ultra-D",
        "MICO-Ultra-O",
    ]

    declared_arguments.append(
        DeclareLaunchArgument(
            "robot_type",
            description="Type of the Flexiv robot. Single-arm: Enlight-L. Dual-arm: Enlight-LL, MICO-Core, MICO-Plus, MICO-Ultra-D, MICO-Ultra-O.",
            default_value="Enlight-L",
            choices=robot_types,
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "robot_sn",
            description="Serial number of the robot to connect to. Remove any space, for example: Enlight-L-123456",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "rdk_control_mode",
            default_value="joint_position",
            description="RDK control mode for the ROS 2 control joint position and velocity interfaces. Options: joint_position, joint_impedance",
            choices=["joint_position", "joint_impedance"],
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "rdk_realtime_mode",
            default_value="false",
            description="Use the real-time RDK modes for the joint position, velocity and Cartesian interfaces, streamed at the controller manager rate. Requires a low-latency host. false (default) selects the non-real-time modes, where the robot's motion generator smooths the commands within the joint and Cartesian motion limits. Options: true, false",
            choices=["true", "false"],
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "withhold_on_timeliness_failure",
            default_value="false",
            description="With rdk_realtime_mode, withhold motion until the controllers are restarted once real-time commands arrive late too often. Enable on a real-time capable host (PREEMPT_RT kernel, real-time priority). false only warns and keeps streaming, as the RDK does. Options: true, false",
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
            "load_gripper",
            default_value="false",
            description="Flag to load the gripper selected by gripper_type as the end-effector of the robot.",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "gripper_type",
            default_value="Grav",
            description="Type of the gripper model, see flexiv_description/config/gripper_types.yaml. Both arms of a dual-arm robot use the same type.",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "device_name",
            default_value="Flexiv-GN01",
            description="Full name of the gripper to be controlled, can be found in Flexiv Elements -> Settings -> Device. For single-arm robots and as the default for both arms of a dual-arm robot.",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "device_name_left",
            default_value=LaunchConfiguration("device_name"),
            description="Gripper device name for the LEFT arm (ARM_1) of a dual-arm robot. Defaults to 'device_name'.",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "device_name_right",
            default_value=LaunchConfiguration("device_name"),
            description="Gripper device name for the RIGHT arm (ARM_2) of a dual-arm robot. Defaults to 'device_name'.",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "kinematics_params_file",
            default_value="",
            description="Kinematics YAML file holding this robot's measured parameters, as generated by flexiv_calibration. Defaults to flexiv_description/config/[robot_type]/default_kinematics.yaml. One file describes the whole robot, including both arms of a dual-arm model.",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "robot_controller",
            default_value="",
            description="Robot controller(s) to start, comma-separated, overriding the "
            "default set for the robot type. Defaults to 'flexiv_arm_controller' for a "
            "single-arm robot, and to 'left_flexiv_arm_controller,"
            "right_flexiv_arm_controller' for a dual-arm robot (plus "
            "'flexiv_torso_controller' on MICO-Plus / MICO-Ultra). Use "
            "'cartesian_motion_force_controller' for Cartesian motion-force control, "
            "which commands every arm of the robot.",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "load_mounted_ft_sensor",
            default_value="false",
            description="Flag to load the mounted force torque sensor.",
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
            description="Enable fake command interfaces for sensors used for simple simulations. \
            Used only if 'use_fake_hardware' parameter is true.",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "warehouse_sqlite_path",
            default_value=os.path.expanduser("~/.ros/warehouse_ros.sqlite"),
            description="Path to the sqlite database used by the warehouse_ros package.",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "start_servo",
            default_value="false",
            description="Start the MoveIt servo node?",
        )
    )

    rdk_install_prefix = LaunchConfiguration("rdk_install_prefix")
    declared_arguments.append(
        DeclareLaunchArgument(
            "rdk_install_prefix",
            default_value=os.path.expanduser("~/rdk_install"),
            description="Prefix where flexiv_rdk and its shared-library dependencies are installed.",
        )
    )

    set_rdk_ld_library_path = SetEnvironmentVariable(
        name="LD_LIBRARY_PATH",
        value=[
            PathJoinSubstitution([rdk_install_prefix, "lib"]),
            PythonExpression(
                [
                    "':' if '",
                    EnvironmentVariable("LD_LIBRARY_PATH", default_value=""),
                    "' else ''",
                ]
            ),
            EnvironmentVariable("LD_LIBRARY_PATH", default_value=""),
        ],
    )

    return LaunchDescription(
        declared_arguments
        + [set_rdk_ld_library_path, OpaqueFunction(function=launch_setup)]
    )
