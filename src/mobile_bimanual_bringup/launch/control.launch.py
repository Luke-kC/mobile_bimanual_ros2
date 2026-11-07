from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    control_config = PathJoinSubstitution(
        [
            FindPackageShare("mobile_bimanual_control"),
            "config",
            "control.yaml",
        ]
    )

    supervisor_node = Node(
        package="mobile_bimanual_control",
        executable="supervisor",
        name="supervisor",
        output="screen",
    )

    command_bridge_node = Node(
        package="mobile_bimanual_control",
        executable="command_bridge",
        name="command_bridge",
        output="screen",
        parameters=[
            control_config,
            {
                "target_timeout_sec": ParameterValue(
                    LaunchConfiguration("target_timeout_sec"),
                    value_type=float,
                ),
            },
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "target_timeout_sec",
                default_value="0.0",
                description="Target watchdog; 0 preserves one-shot commands",
            ),
            supervisor_node,
            command_bridge_node,
        ]
    )
