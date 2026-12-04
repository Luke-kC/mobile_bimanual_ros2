# View, validate, and open recordings

See [Record an MCAP file](../README.md#record-an-mcap-file) for the recording steps and flags.

## Connect Foxglove live

Connect to `ws://localhost:8765`. Supervised bringup starts the bridge. If your launch does not start it, run:

```bash
ros2 launch mobile_bimanual_bringup observability.launch.py
```

## Check what was recorded

The [recording manifest](../config/recording/topics.yaml) lists the default topics. The recorder includes these optional camera streams when they are advertised at startup:

| Camera | Compressed image | CameraInfo |
| --- | --- | --- |
| ZED left | `/cameras/head/image_raw/compressed` | `/cameras/head/camera_info` |
| RealSense | `/realsense/color/image_raw/compressed` | `/realsense/color/camera_info` |
| OAK | `/oak/rgb/image_raw/compressed` | `/oak/rgb/camera_info` |

The ZED UVC backend publishes a live raw image, but it does not provide the two ZED topics listed above. Use the SDK backend if you need those streams in the default recording. Optional RealSense gyro and accelerometer samples can still be recorded with `--no-video`.

## Check validation

Look for `Overall: PASS` after saving. A `Saved:` path confirms the episode was kept, even if validation failed. Check `validation.json` in the episode directory for errors or missing data.

To inspect the bag’s topics and message counts, run:

```bash
ros2 bag info data/recordings/<task>/<episode>/recording
```

## Open a recording in Foxglove

Open the `.mcap` file from `data/recordings/<task>/<episode>/recording/` directly in Foxglove.
