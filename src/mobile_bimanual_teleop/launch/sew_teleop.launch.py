"""Start the ROS SEW bridge and licensed solver as separate Python processes.

Run AFTER the robot's supervised_robot.launch.py in terminal one. The bridge
changes mode and moves to the solver's default ready pose automatically.
"""

import os

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    RegisterEventHandler,
    Shutdown,
)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    sew_dir = LaunchConfiguration("sew_dir")
    worker = ExecuteProcess(
        cmd=[
            PathJoinSubstitution([sew_dir, ".venv", "bin", "python"]),
            "-u",
            PathJoinSubstitution(
                [
                    FindPackageShare("mobile_bimanual_teleop"),
                    "scripts",
                    "sew_worker.py",
                ]
            ),
            "--xr-port",
            LaunchConfiguration("xr_port"),
            "--tracking-delay-s",
            LaunchConfiguration("tracking_delay_s"),
        ],
        output="screen",
        # The provisioner registers a license, but an explicit path makes the
        # runtime independent of the caller's shell environment.
        additional_env={
            "GEO_KIN_LICENSE": LaunchConfiguration("sew_license_file")
        },
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "sew_dir",
                default_value=os.path.expanduser("~/openarm_teleop"),
                description="Absolute path to working SEW repository with .venv",
            ),
            DeclareLaunchArgument("xr_port", default_value="8080"),
            DeclareLaunchArgument("tracking_delay_s", default_value="3.0"),
            DeclareLaunchArgument(
                "sew_license_file",
                default_value=os.environ.get(
                    "GEO_KIN_LICENSE",
                    "/workspace/.sew_private/geo_kin_license.toml",
                ),
                description="Private, signed geo_kin license inside the container",
            ),
            Node(
                package="mobile_bimanual_teleop",
                executable="sew_bridge",
                name="sew_bridge",
                output="screen",
            ),
            worker,
            RegisterEventHandler(
                OnProcessExit(
                    target_action=worker,
                    on_exit=[Shutdown(reason="SEW worker exited")],
                )
            ),
        ]
    )
