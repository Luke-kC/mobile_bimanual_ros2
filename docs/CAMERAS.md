# Launch and configure the RGB cameras

Use this guide to choose a camera launch, select a ZED backend, and check which image topics it provides.

## Choose a launch

- **Robot and cameras:** In the container, run `ros2 launch mobile_bimanual_bringup supervised_robot_cameras.launch.py use_fake_hardware:=false`. This starts the supervised robot, all three cameras, and one Foxglove bridge. Stop any separate robot, camera, and Foxglove launches first.
- **Cameras only:** In the container, run `ros2 launch mobile_bimanual_bringup cameras.launch.py`. This starts the cameras separately from the robot.

The combined launch defaults to the ZED software development kit (SDK). The camera-only launch defaults to USB Video Class (UVC). Both accept `zed_backend:=sdk` and `zed_backend:=uvc`.

Use `enable_realsense:=false`, `enable_oak:=false`, or `enable_zed:=false` to omit a camera. The combined launch also accepts `tracer_can_interface:=<interface>`. Its default `use_fake_hardware:=true` replaces only the OpenArm hardware; the Tracer, pedestal, and cameras still use real devices.

## Set up the ZED SDK container

For SDK mode on Ubuntu 24.04 amd64, use the Linux NVIDIA container. If your existing container lacks the SDK, run `DEVCONTAINER_NVIDIA=1 ./scripts/dev rebuild` on the host.

The image installs CUDA 12.8 development and runtime libraries and ZED SDK 5.5.1. The NVIDIA driver stays on the host. Building the image accepts the [Stereolabs SDK license](https://www.stereolabs.com/SoftwareandServicesLicenseAgreement) through the unattended installer.

The [installer](../.devcontainer/install-zed-sdk.sh) verifies the download checksum and skips the SDK's graphical tools and Python bindings. The build uses the pinned ROS wrapper when the SDK is present. The bundled SDK installer runs only on amd64.

## Check ZED image topics

Both backends publish the left-eye image at `/cameras/head/image_raw`, at 1280 × 720 and 30 frames per second. UVC uses RGB8. The SDK uses unrectified BGR8, so consumers should read the message’s `encoding` field.

The SDK also publishes `/cameras/head/camera_info` and a rectified image at `/zed_sdk/zed_node/rgb/color/rect/image`. Images are retrieved on subscriber demand. Depth, point clouds, tracking, sensor topics, detection, and coordinate transform publishing are disabled.

SDK image headers use `zed_sdk_left_camera_frame_optical`; `head_left_frame_id` applies only to UVC. Supply the camera-to-robot transform separately when needed. Renaming a topic does not change the frame in the message header.

## Switch backends or test the ZED alone

Stop the current camera launch before switching backends, and check that the host or another container is not using the ZED. Use `zed_device` for UVC or `zed_serial_number` for SDK mode. Serial number `0` selects the first camera.

```bash
ros2 launch mobile_bimanual_bringup cameras.launch.py \
  zed_backend:=sdk enable_realsense:=false enable_oak:=false
```

For separate left and right views, enable `video.publish_left_right` in the [ZED SDK configuration](../src/mobile_bimanual_bringup/config/cameras/zed_sdk.yaml). The `rgb` stream still shows the left eye. Calibration is not stored in a persistent volume, so a new container may need internet access to download it again.

## Display OAK images in 3D

The OAK launch starts the camera and color image rectifier without the upstream robot-state publisher. Image and calibration topics keep their optical frame IDs. Add a measured camera mounting transform to the robot description for 3D overlays.

See the [recording and playback guide](DATA_VISUALIZATION_AND_RECORDING.md) for which camera topics the recorder captures.
