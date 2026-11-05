"""Supervised robot plus RGB cameras, with one shared observability launch."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare("mobile_bimanual_bringup")

    def include(filename, arguments):
        # Keep camera launch settings separate from supervised hardware remaps.
        return GroupAction(
            scoped=True,
            actions=[IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([share, "launch", filename])
                ),
                launch_arguments={
                    name: LaunchConfiguration(name) for name in arguments
                }.items(),
            )],
        )

    return LaunchDescription([
        DeclareLaunchArgument(
            "use_fake_hardware", default_value="true",
            description="Use fake OpenArm hardware, as in supervised_robot.launch.py",
        ),
        DeclareLaunchArgument("tracer_can_interface", default_value="can_tracer"),
        DeclareLaunchArgument("enable_realsense", default_value="true"),
        DeclareLaunchArgument("enable_oak", default_value="true"),
        DeclareLaunchArgument("enable_zed", default_value="true"),
        DeclareLaunchArgument(
            "zed_backend", default_value="sdk", choices=["sdk", "uvc"],
            description="SDK requires the NVIDIA container; UVC is also supported",
        ),
        DeclareLaunchArgument("zed_serial_number", default_value="0"),
        DeclareLaunchArgument("zed_device", default_value="/dev/video0"),
        DeclareLaunchArgument(
            "head_left_frame_id", default_value="zed2i_left_optical_frame",
            description="UVC-only output optical frame",
        ),
        include("supervised_robot.launch.py", (
            "use_fake_hardware", "tracer_can_interface",
        )),
        include("cameras.launch.py", (
            "enable_realsense", "enable_oak", "enable_zed", "zed_backend",
            "zed_serial_number", "zed_device", "head_left_frame_id",
        )),
    ])
