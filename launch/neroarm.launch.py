from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


IDENTITY_MATRIX = (
    "[1.0,0.0,0.0,0.0,0.0,0.0,0.0,"
    "0.0,1.0,0.0,0.0,0.0,0.0,0.0,"
    "0.0,0.0,1.0,0.0,0.0,0.0,0.0,"
    "0.0,0.0,0.0,1.0,0.0,0.0,0.0,"
    "0.0,0.0,0.0,0.0,1.0,0.0,0.0,"
    "0.0,0.0,0.0,0.0,0.0,1.0,0.0,"
    "0.0,0.0,0.0,0.0,0.0,0.0,1.0]"
)

LEFT_DIRECTION_MATRIX = "[1,1,1,1,1,1,1]"
RIGHT_DIRECTION_MATRIX = "[1,1,1,1,1,1,1]"
ZERO_OFFSET = "[0.0,0.0,0.0,0.0,0.0,0.0,0.0]"

MOUNTS = {
    "left": ("0.35", "-1.5707963", "-1.5707963"),
    "right": ("-0.35", "-1.5707963", "1.5707963"),
}


def robot_description(side):
    model_name = f"nero_with_{side}_revo2_description.xacro"
    model = PathJoinSubstitution([
        FindPackageShare("neroarm_control"),
        "agx_arm_urdf",
        "nero",
        "urdf",
        model_name,
    ])
    return {
        "robot_description": ParameterValue(Command(["xacro ", model]), value_type=str)
    }


def state_publisher(side):
    y_offset, pitch, yaw = MOUNTS[side]
    prefix = f"{side}/"
    return [
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name=f"{side}_mount_tf",
            arguments=[
                "--x", "0.0",
                "--y", y_offset,
                "--z", "0.70",
                "--roll", "0.0",
                "--pitch", pitch,
                "--yaw", yaw,
                "--frame-id", "world",
                "--child-frame-id", f"{prefix}world",
            ],
            output="screen",
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            namespace=side,
            parameters=[robot_description(side), {"frame_prefix": prefix}],
            remappings=[("joint_states", f"/{side}/joint_states")],
            output="screen",
        ),
    ]


def common_safety_params():
    return {
        "safety_enabled": ParameterValue(
            LaunchConfiguration("safety_enabled"),
            value_type=bool,
        ),
        "base_keepout_radius": ParameterValue(
            LaunchConfiguration("base_keepout_radius"),
            value_type=float,
        ),
        "center_keepout_half_x": ParameterValue(
            LaunchConfiguration("center_keepout_half_x"),
            value_type=float,
        ),
        "center_keepout_half_y": ParameterValue(
            LaunchConfiguration("center_keepout_half_y"),
            value_type=float,
        ),
        "center_keepout_z_min": ParameterValue(
            LaunchConfiguration("center_keepout_z_min"),
            value_type=float,
        ),
        "center_keepout_z_max": ParameterValue(
            LaunchConfiguration("center_keepout_z_max"),
            value_type=float,
        ),
    }


def sim_node(side):
    return Node(
        package="neroarm_control",
        executable="neroarm_sim",
        name=f"{side}_neroarm_sim",
        output="screen",
        parameters=[{
            "side": side,
            "command_topic": LaunchConfiguration(f"{side}_command_topic"),
            "joint_state_topic": f"/{side}/joint_states",
            "joint_direction_matrix": ParameterValue(
                LaunchConfiguration(f"{side}_joint_direction_matrix"),
                value_type=str,
            ),
            "joint_zero_offset": ParameterValue(
                LaunchConfiguration(f"{side}_joint_zero_offset"),
                value_type=str,
            ),
            **common_safety_params(),
        }],
    )


def driver_node(side):
    return Node(
        package="neroarm_control",
        executable="neroarm_driver",
        name=f"{side}_neroarm_driver",
        output="screen",
        parameters=[{
            "side": side,
            "command_topic": LaunchConfiguration(f"{side}_command_topic"),
            "status_topic": LaunchConfiguration(f"{side}_status_topic"),
            "joint_state_topic": f"/{side}/joint_states",
            "can_interface": LaunchConfiguration(f"{side}_can_interface"),
            "execute_motion": ParameterValue(
                LaunchConfiguration("execute_motion"),
                value_type=bool,
            ),
            "connect_on_start": ParameterValue(
                LaunchConfiguration("connect_on_start"),
                value_type=bool,
            ),
            "auto_enable": ParameterValue(
                LaunchConfiguration("auto_enable"),
                value_type=bool,
            ),
            "speed_percent": ParameterValue(
                LaunchConfiguration("speed_percent"),
                value_type=int,
            ),
            "max_command_delta": ParameterValue(
                LaunchConfiguration("max_command_delta"),
                value_type=float,
            ),
            "home_on_shutdown": ParameterValue(
                LaunchConfiguration("home_on_shutdown"),
                value_type=bool,
            ),
            "shutdown_home_timeout": ParameterValue(
                LaunchConfiguration("shutdown_home_timeout"),
                value_type=float,
            ),
            "shutdown_home_tolerance": ParameterValue(
                LaunchConfiguration("shutdown_home_tolerance"),
                value_type=float,
            ),
            "joint_direction_matrix": ParameterValue(
                LaunchConfiguration(f"{side}_joint_direction_matrix"),
                value_type=str,
            ),
            "joint_zero_offset": ParameterValue(
                LaunchConfiguration(f"{side}_joint_zero_offset"),
                value_type=str,
            ),
            **common_safety_params(),
        }],
    )


def dance_node():
    return Node(
        package="neroarm_control",
        executable="neroarm_dance",
        name="neroarm_dance",
        output="screen",
        parameters=[{
            "left_command_topic": LaunchConfiguration("left_command_topic"),
            "right_command_topic": LaunchConfiguration("right_command_topic"),
            "action_id_topic": LaunchConfiguration("action_id_topic"),
            "group_id_topic": LaunchConfiguration("group_id_topic"),
            "dance_group": ParameterValue(
                LaunchConfiguration("dance_group"),
                value_type=int,
            ),
            "speed_scale": ParameterValue(
                LaunchConfiguration("speed_scale"),
                value_type=float,
            ),
            "action_duration": ParameterValue(
                LaunchConfiguration("action_duration"),
                value_type=float,
            ),
            "wrist_scale": ParameterValue(
                LaunchConfiguration("wrist_scale"),
                value_type=float,
            ),
            "j2_offset_deg": ParameterValue(
                LaunchConfiguration("j2_offset_deg"),
                value_type=float,
            ),
            "publish_rate": ParameterValue(
                LaunchConfiguration("publish_rate"),
                value_type=float,
            ),
            "mirror_right": ParameterValue(
                LaunchConfiguration("mirror_right"),
                value_type=bool,
            ),
        }],
        condition=IfCondition(LaunchConfiguration("dance")),
    )


def launch_setup(context, *args, **kwargs):
    mode = LaunchConfiguration("mode").perform(context).strip().lower()
    dual = LaunchConfiguration("dual").perform(context).strip().lower() in ("true", "1", "yes", "on")
    side = LaunchConfiguration("side").perform(context).strip().lower()
    if side not in MOUNTS:
        side = "left"
    sides = ["left", "right"] if dual else [side]

    nodes = []
    for arm_side in sides:
        nodes.extend(state_publisher(arm_side))
        nodes.append(driver_node(arm_side) if mode == "real" else sim_node(arm_side))

    nodes.append(dance_node())
    nodes.append(Node(
        package="rviz2",
        executable="rviz2",
        name="neroarm_rviz",
        arguments=[
            "-d",
            PathJoinSubstitution([
                FindPackageShare("neroarm_control"),
                "config",
                "neroarm.rviz",
            ]),
        ],
        condition=IfCondition(LaunchConfiguration("rviz")),
        output="screen",
    ))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="sim"),
        DeclareLaunchArgument("dual", default_value="true"),
        DeclareLaunchArgument("side", default_value="left"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("dance", default_value="false"),
        DeclareLaunchArgument("execute_motion", default_value="true"),
        DeclareLaunchArgument("connect_on_start", default_value="true"),
        DeclareLaunchArgument("auto_enable", default_value="true"),
        DeclareLaunchArgument("speed_percent", default_value="20"),
        DeclareLaunchArgument("max_command_delta", default_value="0.10"),
        DeclareLaunchArgument("home_on_shutdown", default_value="true"),
        DeclareLaunchArgument("shutdown_home_timeout", default_value="4.0"),
        DeclareLaunchArgument("shutdown_home_tolerance", default_value="0.03"),
        DeclareLaunchArgument("left_can_interface", default_value="can1"),
        DeclareLaunchArgument("right_can_interface", default_value="can0"),
        DeclareLaunchArgument("left_command_topic", default_value="/left/neroarm/command_joints"),
        DeclareLaunchArgument("right_command_topic", default_value="/right/neroarm/command_joints"),
        DeclareLaunchArgument("left_status_topic", default_value="/left/neroarm/status_joints"),
        DeclareLaunchArgument("right_status_topic", default_value="/right/neroarm/status_joints"),
        DeclareLaunchArgument("left_joint_direction_matrix", default_value=LEFT_DIRECTION_MATRIX),
        DeclareLaunchArgument("right_joint_direction_matrix", default_value=RIGHT_DIRECTION_MATRIX),
        DeclareLaunchArgument("left_joint_zero_offset", default_value=ZERO_OFFSET),
        DeclareLaunchArgument("right_joint_zero_offset", default_value=ZERO_OFFSET),
        DeclareLaunchArgument("dance_group", default_value="1"),
        DeclareLaunchArgument("speed_scale", default_value="1.0"),
        DeclareLaunchArgument("action_duration", default_value="1.0"),
        DeclareLaunchArgument("wrist_scale", default_value="0.65"),
        DeclareLaunchArgument("j2_offset_deg", default_value="-45.0"),
        DeclareLaunchArgument("publish_rate", default_value="30.0"),
        DeclareLaunchArgument("mirror_right", default_value="true"),
        DeclareLaunchArgument("action_id_topic", default_value="/neroarm_dance/action_id"),
        DeclareLaunchArgument("group_id_topic", default_value="/neroarm_dance/group_id"),
        DeclareLaunchArgument("safety_enabled", default_value="true"),
        DeclareLaunchArgument("base_keepout_radius", default_value="0.18"),
        DeclareLaunchArgument("center_keepout_half_x", default_value="0.28"),
        DeclareLaunchArgument("center_keepout_half_y", default_value="0.45"),
        DeclareLaunchArgument("center_keepout_z_min", default_value="0.50"),
        DeclareLaunchArgument("center_keepout_z_max", default_value="1.35"),
        OpaqueFunction(function=launch_setup),
    ])
