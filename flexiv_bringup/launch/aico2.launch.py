from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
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


def generate_launch_description():
    arm_type_param_name = "arm_type"
    robot_sn_left_param_name = "robot_sn_left"
    robot_sn_right_param_name = "robot_sn_right"
    rdk_control_mode_param_name = "rdk_control_mode"
    robot_controller_param_name = "robot_controller"
    start_rviz_param_name = "start_rviz"
    use_fake_hardware_param_name = "use_fake_hardware"
    fake_sensor_commands_param_name = "fake_sensor_commands"
    load_gripper_left_param_name = "load_gripper_left"
    gripper_type_left_param_name = "gripper_type_left"
    device_name_left_param_name = "device_name_left"
    load_gripper_right_param_name = "load_gripper_right"
    gripper_type_right_param_name = "gripper_type_right"
    device_name_right_param_name = "device_name_right"
    load_mounted_ft_sensor_left_param_name = "load_mounted_ft_sensor_left"
    load_mounted_ft_sensor_right_param_name = "load_mounted_ft_sensor_right"
    robot_type_param_name = "robot_type"
    external_axis_prefix_param_name = "external_axis_prefix"
    kinematics_params_file_left_param_name = "kinematics_params_file_left"
    kinematics_params_file_right_param_name = "kinematics_params_file_right"

    # Declare arguments
    declared_arguments = []

    declared_arguments.append(
        DeclareLaunchArgument(
            arm_type_param_name,
            description="Arm carried by the platform. Empty picks the arm the "
            "selected robot_type actually carries: Rizon4 for the AICO2-4 "
            "platforms, Rizon10 for the AICO2-10 ones.",
            default_value="",
            choices=["", "Rizon4", "Rizon10"],
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            robot_sn_left_param_name,
            description="Serial number of the left robot.",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            robot_sn_right_param_name,
            description="Serial number of the right robot.",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            rdk_control_mode_param_name,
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
            robot_controller_param_name,
            default_value="rizon_arm_controller",
            description="Robot controller to start. rizon_arm_controller starts \
            left_rizon_arm_controller and right_rizon_arm_controller, \
            cartesian_motion_force_controller starts one controller for both arms.",
            choices=["rizon_arm_controller", "cartesian_motion_force_controller"],
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            start_rviz_param_name,
            default_value="true",
            description="Start RViz automatically with the launch file",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            use_fake_hardware_param_name,
            default_value="false",
            description="Start robot with fake hardware mirroring command to its states.",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            fake_sensor_commands_param_name,
            default_value="false",
            description="Enable fake command interfaces for sensors used for simple simulations.",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            load_gripper_left_param_name,
            default_value="false",
            description="Flag to load the gripper selected by gripper_type_left as the end-effector of the left robot.",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            gripper_type_left_param_name,
            default_value="Grav",
            description="Type of the left gripper model, see flexiv_description/config/gripper_types.yaml",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            device_name_left_param_name,
            default_value="Flexiv-GN01",
            description="Full name of the left gripper to be controlled, can be found in Flexiv Elements -> Settings -> Device",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            load_gripper_right_param_name,
            default_value="false",
            description="Flag to load the gripper selected by gripper_type_right as the end-effector of the right robot.",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            gripper_type_right_param_name,
            default_value="Grav",
            description="Type of the right gripper model, see flexiv_description/config/gripper_types.yaml",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            device_name_right_param_name,
            default_value="Flexiv-GN01",
            description="Full name of the right gripper to be controlled, can be found in Flexiv Elements -> Settings -> Device",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            load_mounted_ft_sensor_left_param_name,
            default_value="false",
            description="Flag to load the mounted force torque sensor for the left robot. Only available for Rizon4, Rizon4R, Rizon10 and Rizon10R.",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            load_mounted_ft_sensor_right_param_name,
            default_value="false",
            description="Flag to load the mounted force torque sensor for the right robot. Only available for Rizon4, Rizon4R, Rizon10 and Rizon10R.",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            robot_type_param_name,
            default_value="AICO2-4",
            description="Type of the AICO2 platform.",
            choices=AICO2_TYPES,
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            external_axis_prefix_param_name,
            default_value="",
            description="Prefix for the external axis links and joints.",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            kinematics_params_file_left_param_name,
            default_value="",
            description="Kinematics YAML file holding the left robot's measured parameters, as generated by flexiv_calibration. Defaults to the nominal values shipped in flexiv_description.",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            kinematics_params_file_right_param_name,
            default_value="",
            description="Kinematics YAML file holding the right robot's measured parameters, as generated by flexiv_calibration. Defaults to the nominal values shipped in flexiv_description.",
        )
    )

    # Initialize Arguments
    arm_type = LaunchConfiguration(arm_type_param_name)
    robot_sn_left = LaunchConfiguration(robot_sn_left_param_name)
    robot_sn_right = LaunchConfiguration(robot_sn_right_param_name)
    rdk_control_mode = LaunchConfiguration(rdk_control_mode_param_name)
    rdk_realtime_mode = LaunchConfiguration("rdk_realtime_mode")
    withhold_on_timeliness_failure = LaunchConfiguration(
        "withhold_on_timeliness_failure"
    )
    robot_controller = LaunchConfiguration(robot_controller_param_name)
    start_rviz = LaunchConfiguration(start_rviz_param_name)
    use_fake_hardware = LaunchConfiguration(use_fake_hardware_param_name)
    fake_sensor_commands = LaunchConfiguration(fake_sensor_commands_param_name)
    load_gripper_left = LaunchConfiguration(load_gripper_left_param_name)
    gripper_type_left = LaunchConfiguration(gripper_type_left_param_name)
    device_name_left = LaunchConfiguration(device_name_left_param_name)
    load_gripper_right = LaunchConfiguration(load_gripper_right_param_name)
    gripper_type_right = LaunchConfiguration(gripper_type_right_param_name)
    device_name_right = LaunchConfiguration(device_name_right_param_name)
    load_mounted_ft_sensor_left = LaunchConfiguration(
        load_mounted_ft_sensor_left_param_name
    )
    load_mounted_ft_sensor_right = LaunchConfiguration(
        load_mounted_ft_sensor_right_param_name
    )
    robot_type = LaunchConfiguration(robot_type_param_name)
    external_axis_prefix = LaunchConfiguration(external_axis_prefix_param_name)
    kinematics_params_file_left = LaunchConfiguration(
        kinematics_params_file_left_param_name
    )
    kinematics_params_file_right = LaunchConfiguration(
        kinematics_params_file_right_param_name
    )
    # Empty means 'use the arm this platform carries'. flexiv_description derives
    # that from robot_type, so emitting the tokens unconditionally would shadow it
    # and give an AICO2-10 platform Rizon4 arms.
    arm_type_right = PythonExpression(
        [
            "{'Rizon4': 'Rizon4R', 'Rizon10': 'Rizon10R'}.get('",
            arm_type,
            "', '",
            arm_type,
            "')",
        ]
    )
    arm_type_xacro_args = [
        PythonExpression(
            ["'arm_type_left:=", arm_type, " ' if '", arm_type, "' else ''"]
        ),
        PythonExpression(
            ["'arm_type_right:=", arm_type_right, " ' if '", arm_type, "' else ''"]
        ),
    ]
    # Passing an empty path through would reach xacro.load_yaml('') and abort.
    kinematics_xacro_args = [
        PythonExpression(
            [
                "'kinematics_parameters_file_left:=",
                kinematics_params_file_left,
                " ' if '",
                kinematics_params_file_left,
                "' else ''",
            ]
        ),
        PythonExpression(
            [
                "'kinematics_parameters_file_right:=",
                kinematics_params_file_right,
                " ' if '",
                kinematics_params_file_right,
                "' else ''",
            ]
        ),
    ]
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

    # Construct prefixes

    set_prefix_left = SetLaunchConfiguration(
        name="prefix_left",
        # Matches compute_arm_prefix in flexiv_description: the separator only
        # appears when the part it separates is non-empty.
        value=PythonExpression(
            [
                "'left_' + '",
                robot_sn_left,
                "' + '_' if '",
                robot_sn_left,
                "' else 'left_'",
            ]
        ),
    )
    set_prefix_right = SetLaunchConfiguration(
        name="prefix_right",
        value=PythonExpression(
            [
                "'right_' + '",
                robot_sn_right,
                "' + '_' if '",
                robot_sn_right,
                "' else 'right_'",
            ]
        ),
    )
    # External axis joints are named after the robot type lowercased with dashes
    # as underscores, e.g. AICO2-10E -> aico2_10e. The controller config
    # reads it as $(var external_axis_type).
    set_external_axis_type = SetLaunchConfiguration(
        name="external_axis_type",
        value=PythonExpression(["'", robot_type, "'.lower().replace('-', '_')"]),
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
                " ",
            ]
            + arm_type_xacro_args
            + kinematics_xacro_args
        ),
        value_type=str,
    )

    robot_description = {"robot_description": robot_description_content}

    # RViZ
    rviz_config_file = PathJoinSubstitution(
        [FindPackageShare("flexiv_description"), "rviz", "view_flexiv.rviz"]
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["-d", rviz_config_file],
        condition=IfCondition(start_rviz),
    )

    # Robot controllers. One file covers every AICO2 platform: the external axis
    # joint names come from $(var external_axis_type).
    robot_controllers = PathJoinSubstitution(
        [
            FindPackageShare("flexiv_bringup"),
            "config",
            "aico2_controllers.yaml",
        ]
    )

    # Controller Manager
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

    # Robot state publisher
    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="both",
        parameters=[robot_description],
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

    # Arm controllers load inactive when another robot controller is chosen (--switch-asap is a no-op)
    arm_controller_activation = PythonExpression(
        [
            "'--switch-asap' if '",
            robot_controller,
            "' == 'rizon_arm_controller' else '--inactive'",
        ]
    )

    # Run left arm controller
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
            arm_controller_activation,
        ],
    )

    # Run right arm controller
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
            arm_controller_activation,
        ],
    )

    # Run the Cartesian motion-force controller, which commands both arms
    cartesian_motion_force_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        parameters=[ParameterFile(robot_controllers, allow_substs=True)],
        arguments=[
            "cartesian_motion_force_controller",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "60",
        ],
        condition=IfCondition(
            PythonExpression(
                ["'", robot_controller, "' == 'cartesian_motion_force_controller'"]
            )
        ),
    )

    # Run Flexiv robot states broadcaster left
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

    # Run Flexiv robot states broadcaster right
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

    # Include gripper launch files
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
            "gripper_node_name": "left_gripper_node",
            "robot_sn": robot_sn_left,
            "credentials_dir": LaunchConfiguration("credentials_dir_left"),
            "device_name": device_name_left,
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
            "gripper_node_name": "right_gripper_node",
            "robot_sn": robot_sn_right,
            "credentials_dir": LaunchConfiguration("credentials_dir_right"),
            "device_name": device_name_right,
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

    # Delay Cartesian controller start after right controller, so it also waits for both grippers
    delay_cartesian_controller_after_right_controller = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=right_rizon_arm_controller_spawner,
            on_exit=[cartesian_motion_force_controller_spawner],
        )
    )

    # Delay rviz start after right controller
    delay_rviz_after_right_controller = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=right_rizon_arm_controller_spawner,
            on_exit=[rviz_node],
        )
    )

    nodes = [
        set_prefix_left,
        set_prefix_right,
        set_external_axis_type,
        ros2_control_node,
        joint_state_publisher_node,
        robot_state_publisher_node,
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
        delay_cartesian_controller_after_right_controller,
        delay_rviz_after_right_controller,
    ]

    return LaunchDescription(declared_arguments + nodes)
