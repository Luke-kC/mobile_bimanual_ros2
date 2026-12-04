# Data Visualization and Recording
This project uses Foxglove as the primary visualization software and `.mcap`
as the primary recorded data format.

## Live
To launch Foxglove by itself.
```zsh
ros2 launch mobile_bimanual_bringup observability.launch.py
```
Then open Foxglove and connect to:
```
ws://localhost:8765
```

## Record data to `.mcap`
```zsh
./scripts/record_mcap.sh
```

To record the configured topics without video feeds:
```zsh
./scripts/record_mcap.sh --no-video
```
This excludes raw and compressed image messages while retaining `CameraInfo`
and all other configured topics. Exclusions are shown at preflight and saved in
episode metadata; the episode's topic manifest reflects the selected mode.
Without the flag, camera recording is unchanged.

For arm/pedestal-only bringup without the Tracer base:
```zsh
./scripts/record_mcap.sh --no-tracer
# Combine with --no-video if desired:
./scripts/record_mcap.sh --no-tracer --no-video
```
`--no-tracer` excludes `/odom`, `/odom/raw`, `/odom/filter_status`,
`/tracer_status`, `/tracer/raw_tf`, `/cmd_vel`, and `/hardware/cmd_vel`
from recording and required-topic checks. Shared `/tf` and arm/pedestal topics
are unchanged. Exclusions are shown at preflight and saved in episode metadata
and the episode's filtered topic manifest, also used for recording validation.
Without this flag, Tracer topic requirements remain unchanged.

`manual_arm_test.launch.py` also starts RealSense with only its native gyro and
accelerometer streams enabled (no images or IMU fusion). The recorder captures
`/realsense/gyro/sample` and `/realsense/accel/sample` as `sensor_msgs/msg/Imu`
when advertised at preflight, including with `--no-video`. Both are optional:
launches without these streams can still record and validate normally. No
conversion or relay topics are added. Do not run another RealSense driver
alongside the manual launch; a disconnected camera may produce driver warnings
but missing IMU topics do not block recording.

While recording, press **Enter or Ctrl+C** to stop. Both finalize the MCAP and
prompt `Save this episode? [Y/n]`. Discarding requires typing `DELETE` to confirm.
Saved episodes then prompt for the result and optional notes; Ctrl+C to stop
does not automatically mark an episode aborted.

Alongside the existing robot topics, the recorder captures these existing
camera topics when advertised, using their live names unchanged:

| Camera | Compressed image | CameraInfo |
| --- | --- | --- |
| ZED left | `/cameras/head/image_raw/compressed` | `/cameras/head/camera_info` |
| RealSense | `/realsense/color/image_raw/compressed` | `/realsense/color/camera_info` |
| OAK | `/oak/rgb/image_raw/compressed` | `/oak/rgb/camera_info` |

No extra encoders, remapping, or camera-specific validation are started.
The same Foxglove topic selections work for live viewing and playback.
Missing camera topics are listed as optional at preflight. The current UVC
left-eye cropper does not publish a compressed image or CameraInfo; the SDK
backend provides the head topics above.

## Inspect the recorded file
```zsh
ros2 bag info data/recordings/<task>/<episode>/recording
```

## Replay file as if it was live
```zsh
ros2 launch mobile_bimanual_bringup observability.launch.py
ros2 bag play data/recordings/<task>/<episode>/recording
```
