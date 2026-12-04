"""Direct held-position steps for manual arm vibration tests.

Run instead of the normal hardware bringup, never alongside it. Publish all
seven positions (joint1 through joint7, radians) as Float64MultiArray to
/leader/{left,right}_forward_position_controller/commands. Each command is
held until replaced: this is a position step, not a timed impulse.

No command bridge, supervisor, mode gate, target watchdog, or software slew
limiter is started. Motor gains and hardware/driver protections are unchanged.
The existing combined bringup supplies the pedestal driver, robot description,
joint-state relays, RViz, and Foxglove.
RealSense runs gyro/accel only, publishing its native raw sample topics.
"""

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription(
        [
            LogInfo(
                msg=(
                    "MANUAL ARM TEST: use instead of normal hardware bringup. "
                    "Direct position commands persist until replaced; no software "
                    "target watchdog, step limit, or slew limit. Keep workspace "
                    "clear and E-stop available. No test commands are generated."
                ),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [FindPackageShare("mobile_bimanual_bringup"), "launch",
                         "pedestal_openarm.launch.py"]
                    )
                ),
                launch_arguments={
                    "use_fake_hardware": "false",
                    "launch_foxglove": "true",
                }.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [FindPackageShare("realsense2_camera"), "launch",
                         "rs_launch.py"]
                    )
                ),
                launch_arguments={
                    "camera_namespace": "",
                    "camera_name": "realsense",
                    "config_file": "''",
                    "enable_color": "false",
                    "enable_depth": "false",
                    "enable_infra": "false",
                    "enable_infra1": "false",
                    "enable_infra2": "false",
                    "enable_gyro": "true",
                    "enable_accel": "true",
                    "unite_imu_method": "0",
                }.items(),
            ),
        ]
    )
