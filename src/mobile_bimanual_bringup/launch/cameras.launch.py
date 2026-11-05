"""Standalone three-camera bringup, independent of robot hardware bringup."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EqualsSubstitution, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer, Node, SetRemap
from launch_ros.descriptions import ComposableNode
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    share = FindPackageShare("mobile_bimanual_bringup")

    def config(filename):
        return PathJoinSubstitution([share, "config", "cameras", filename])

    realsense = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare("realsense2_camera"), "launch", "rs_launch.py"
            ])
        ),
        launch_arguments={
            "camera_namespace": "",
            "camera_name": "realsense",
            "config_file": config("realsense.yaml"),
        }.items(),
        condition=IfCondition(LaunchConfiguration("enable_realsense")),
    )

    # The upstream camera.launch.py always starts an OAK robot_state_publisher,
    # even with publish_tf_from_calibration=false. That publishes a second
    # /robot_description and an unmounted camera TF tree. Load only the image
    # components here; the main robot owns its model and transforms.
    oak = ComposableNodeContainer(
        name="oak_container",
        namespace="",
        package="rclcpp_components",
        executable="component_container",
        output="screen",
        composable_node_descriptions=[
            ComposableNode(
                package="depthai_ros_driver",
                plugin="depthai_ros_driver::Camera",
                name="oak",
                parameters=[config("oak.yaml")],
            ),
            ComposableNode(
                package="image_proc",
                plugin="image_proc::RectifyNode",
                name="rectify_color_node",
                remappings=[
                    ("image", "/oak/rgb/image_raw"),
                    ("camera_info", "/oak/rgb/camera_info"),
                    ("image_rect", "/oak/rgb/image_rect"),
                    ("image_rect/compressed", "/oak/rgb/image_rect/compressed"),
                    ("image_rect/compressedDepth", "/oak/rgb/image_rect/compressedDepth"),
                    ("image_rect/theora", "/oak/rgb/image_rect/theora"),
                ],
            ),
        ],
        condition=IfCondition(LaunchConfiguration("enable_oak")),
    )

    zed = Node(
        package="usb_cam",
        executable="usb_cam_node_exe",
        namespace="cameras/head_stereo",
        name="usb_cam",
        output="screen",
        parameters=[config("zed.yaml"), {
            "video_device": LaunchConfiguration("zed_device"),
        }],
        condition=IfCondition(LaunchConfiguration("enable_zed")),
    )

    head_left = Node(
        package="mobile_bimanual_bringup",
        executable="zed_left_image",
        namespace="cameras/head",
        name="zed_left_image",
        output="screen",
        parameters=[{
            "input_topic": "/cameras/head_stereo/image_raw",
            "output_topic": "/cameras/head/image_raw",
            "output_frame_id": LaunchConfiguration("head_left_frame_id"),
        }],
        condition=IfCondition(LaunchConfiguration("enable_zed")),
    )

    zed_sdk = GroupAction(
        condition=IfCondition(EqualsSubstitution(LaunchConfiguration("zed_backend"), "sdk")),
        actions=[
            # Keep the existing consumer topic, but use the SDK's unrectified
            # left eye. Do not run the UVC side-by-side cropper in SDK mode.
            SetRemap(
                src="/zed_sdk/zed_node/rgb/color/raw/image",
                dst="/cameras/head/image_raw",
            ),
            SetRemap(
                src="/zed_sdk/zed_node/rgb/color/raw/camera_info",
                dst="/cameras/head/camera_info",
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([
                        FindPackageShare("zed_wrapper"), "launch", "zed_camera.launch.py"
                    ])
                ),
                launch_arguments={
                    "camera_model": "zed2i",
                    "camera_name": "zed_sdk",
                    "serial_number": LaunchConfiguration("zed_serial_number"),
                    "ros_params_override_path": config("zed_sdk.yaml"),
                    "publish_urdf": "false",
                    "publish_tf": "false",
                    "publish_map_tf": "false",
                    "publish_imu_tf": "false",
                }.items(),
                condition=IfCondition(LaunchConfiguration("enable_zed")),
            ),
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument("enable_realsense", default_value="true"),
        DeclareLaunchArgument("enable_oak", default_value="true"),
        DeclareLaunchArgument("enable_zed", default_value="true"),
        DeclareLaunchArgument(
            "zed_backend", default_value="uvc", choices=["uvc", "sdk"],
            description="ZED capture backend; sdk requires the Linux NVIDIA image",
        ),
        DeclareLaunchArgument(
            "zed_serial_number", default_value="0",
            description="SDK camera serial number (0 selects the first camera); SDK only",
        ),
        DeclareLaunchArgument(
            "zed_device", default_value="/dev/video0",
            description="ZED UVC image device (prefer /dev/v4l/by-id/...-video-index0)",
        ),
        DeclareLaunchArgument(
            "head_left_frame_id", default_value="zed2i_left_optical_frame",
            description="UVC-only left optical frame; SDK uses zed_sdk_left_camera_frame_optical",
        ),
        realsense,
        oak,
        GroupAction(
            condition=IfCondition(EqualsSubstitution(LaunchConfiguration("zed_backend"), "uvc")),
            actions=[zed, head_left],
        ),
        zed_sdk,
    ])
