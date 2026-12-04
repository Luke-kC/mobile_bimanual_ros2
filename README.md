# mobile_bimanual_ros2

ROS 2 Jazzy workspace for a mobile bimanual manipulation platform built from an AgileX Tracer base, a telescoping pedestal, and two OpenArm v1.0 arms.

## Requirements

- **Linux host:** Ubuntu 24.04 (the development target), Docker Engine, and the [Dev Container CLI](https://github.com/devcontainers/cli). The host needs working USB/CAN drivers. ROS 2 runs inside the development container for the main workspace.
- **Hardware:** USB connections for the dual-channel OpenArm CAN adapter, Tracer CAN adapter, and pedestal ESP32 as needed.
- **Development:** Git; a terminal or editor with Dev Containers support. See [development notes](docs/DEVELOPMENT.md) for container, editor, GPU, and GUI details.

## First-time setup on a new Linux computer

Run these steps once on the Linux host before starting the robot.

1. **Check the host tools.** Install Git, Docker Engine, and the Dev Container CLI. Run these as your user without `sudo`:

   ```bash
   docker ps
   devcontainer --version
   ```

2. **Clone the repository.** The SSH URL requires a GitHub SSH key with access to the repository.

   ```bash
   git clone git@github.com:Luke-kC/mobile_bimanual_ros2.git
   cd mobile_bimanual_ros2
   ```

3. **Install camera rules if needed.** For OAK and RealSense, run this from the repository root:

   ```bash
   ./scripts/install_camera_rules.sh
   ```

   Then unplug and reconnect those cameras.
4. **Install CAN naming rules.** Connect both CAN adapters, then run:

   ```bash
   ./scripts/install_can_rules.sh
   ```

   Once it reports success, save your work and reboot:

   ```bash
   sudo reboot
   ```

5. **Verify the CAN names and wiring.** After reboot, run:

   ```bash
   ip -brief link show type can
   ```

   Check the names against the physical connections:

   - **Right OpenArm:** `can_arm_r` on PEAK channel 0.
   - **Left OpenArm:** `can_arm_l` on PEAK channel 1.
   - **Tracer base:** `can_tracer` on the candleLight adapter.

   If the names don’t match, check one adapter at a time and compare its identifiers with the [CAN naming rules](config/can/). The PEAK rules match channel IDs; the candleLight rule matches the adapter’s USB serial.

6. **Prepare optional features.** For SEW mimic, prepare the licensed solver bundle using the [SEW setup guide](docs/SEW_CONTAINER_SETUP.md#one-time-preparation-on-the-host). For ZED SDK mode, check the [NVIDIA container requirements](docs/CAMERAS.md#set-up-the-zed-sdk-container).
7. **Follow [Normal startup](#normal-startup-after-initial-setup).** The first `./scripts/dev up` installs dependencies and builds the workspace. If setup fails at the workspace build step, fix the reported build error, then run `./scripts/build.sh` inside the container and reopen the shell.

## Normal startup (after initial setup)

1. **Bring up CAN on the host.** With hardware controllers stopped, run this from the repository root:

   ```bash
   ./scripts/can_up.sh
   ```

   Continue when it reports `All CAN interfaces configured successfully.`
2. **Plug in the pedestal ESP32**, then start and enter the container:

   ```bash
   ./scripts/dev up
   ./scripts/dev shell
   ```

   Inside the container, open a four-pane grid:

   ```bash
   ./scripts/tmux-ros.sh
   ```

3. **Check the pedestal in the container.**

   ```bash
   ls -l /dev/pedestal
   ```

   If it’s missing, keep the ESP32 plugged in and run this on the host:

   ```bash
   DEVCONTAINER_PEDESTAL=1 ./scripts/dev rebuild
   ```

   Reopen the shell and check again before launching.
4. **Launch the supervised robot** inside the container:

   ```bash
   ros2 launch mobile_bimanual_bringup supervised_robot.launch.py use_fake_hardware:=false
   ```

   **With cameras:** Run this instead. The default ZED backend requires the NVIDIA container with the ZED SDK installed; see the [camera guide](docs/CAMERAS.md).

   ```bash
   ros2 launch mobile_bimanual_bringup supervised_robot_cameras.launch.py use_fake_hardware:=false
   ```

5. **Check the robot before teleop.** Run these commands in a spare tmux pane:

   ```bash
   ros2 control list_controllers -c /leader/controller_manager
   ros2 topic echo /pedestal/position_valid --once
   ```

   Continue when both forward-position arm controllers and both gripper controllers are `active`, and the pedestal reports `data: true`.
6. **Connect Foxglove** to `ws://localhost:8765`. The launch starts the bridge. Check that `/mobile_bimanual/operating_mode` reports `no_motion`.
7. **Choose how to teleoperate.** Use another tmux pane and leave the robot launch running in its pane.

   - **SEW mimic:** Clear the arm workspace and keep the E-stop within reach. SEW selects `manipulation` and moves both arms to the solver’s ready pose (defaults to elbows at 90 degrees).

     ```bash
     ros2 launch mobile_bimanual_teleop sew_teleop.launch.py
     ```

     Once XRT connects and detects valid hand tracking, you have 3 seconds to move your hands into the starting pose before teleoperation begins.

   - **Manual teleop:** Select `base_motion` for the Tracer, `height_adjust` for the pedestal, or `manipulation` for an arm teleop client. For example, to enable base teleop:

     ```bash
     ros2 service call /mobile_bimanual/set_operating_mode \
       mobile_bimanual_interfaces/srv/SetOperatingMode "{mode: base_motion}"
     ```

     You can also do this via a service call in Foxglove (much easier).

     Check for `success: true` and the requested `current_mode`, then start your teleop client. Foxglove has a `/cmd_vel` panel that can be used to drive the base around. Request `no_motion` when you’re done.

     For the pedestal, use the [Pedestal Control panel](tools/foxglove/pedestal-control/README.md) in `height_adjust` mode.

### Finish a SEW session

1. **Stop SEW.** Press Ctrl+C in the SEW pane and wait for it to exit. Leave the supervised robot launch running.
2. **Park the arms.** Remove any objects from the grippers and clear the arm workspace. From a tmux pane in the container, run:

   ```bash
   ros2 run mobile_bimanual_control park_robot
   ```

3. **Check the result.** The command moves both arms to joint zero and closes both grippers. Parking caps arm targets at `0.25 rad/s` per joint, and a lower shared limit still applies. Check that the command reports success. It requests `no_motion` on exit, and the motors may still hold torque.

### Record an MCAP file

1. **Start the recorder.** With the robot running, use a spare tmux pane and run this from the repository root. Add any flags you need from the list below.

   ```bash
   ./scripts/record_mcap.sh
   ```
2. **Enter a task description.** Check the topic list before recording. Missing or mismatched required topics stop the recorder; missing optional topics do not. Press Enter to start.
3. **Stop and save.** Press Enter or Ctrl+C to stop, then answer the save prompt. If you save, select a result and add any notes. The recorder validates the saved bag.

By default, the bag is saved at `data/recordings/<task>/<episode>/recording`. To inspect it, substitute your task and episode names:

```bash
ros2 bag info 'data/recordings/<task>/<episode>/recording'
```

See the [recording and playback guide](docs/DATA_VISUALIZATION_AND_RECORDING.md) for camera topic details and playback.

#### Recording flags

- **`--no-video`**: Skip raw and compressed images. Keep camera calibration messages (`CameraInfo`) and other configured topics.
- **`--no-tracer`**: Skip Tracer odometry, status, raw frame transforms, and command topics. Use this for arm-and-pedestal sessions without the base.
- **`--manifest PATH`**: Read topic names, types, and requirements from a different YAML file. Defaults to `config/recording/topics.yaml`.
- **`--output PATH`**: Set the directory that contains the task and episode folders. Defaults to `data/recordings/`.
- **`--calibration-id ID`**: Store a calibration ID in the episode metadata. Defaults to `unassigned`.
- **`-h`, `--help`**: Show the available flags and exit.

You can combine flags. For example, to record without the Tracer or video:

```bash
./scripts/record_mcap.sh --no-tracer --no-video
```

## Where to adjust hardware settings

This section covers settings maintained in this repository. Start with [`control.yaml`](src/mobile_bimanual_control/config/control.yaml) to adjust the arm command speed during supervised teleoperation.

- **OpenArm command speed:** In [`control.yaml`](src/mobile_bimanual_control/config/control.yaml), `max_velocity_rad_s` defaults to `0.5` radians per second per joint. It limits how fast the command bridge changes its position commands. `max_target_step_rad` limits accepted target jumps; `max_tracking_error_rad` sets the tracking-fault threshold.
- **OpenArm controllers and limits:** [`openarm_leader_controllers.yaml`](src/mobile_bimanual_bringup/config/controllers/openarm_leader_controllers.yaml) sets controller types, update rate, and trajectory interpolation. The command bridge and SEW check the local [joint-limit table](src/mobile_bimanual_control/mobile_bimanual_control/core/joints.py).
- **SEW and gripper motion:** [`sew_bridge_node.py`](src/mobile_bimanual_teleop/mobile_bimanual_teleop/ros/sew_bridge_node.py#L50-L80) defines `max_homing_step_rad`, `max_teleop_step_rad`, and `gripper_max_step_m`. These govern SEW target steps; arm targets still pass through the command bridge. The gripper step setting applies to SEW.
- **Tracer base:** Use `tracer_can_interface` on the launch to select the base’s CAN interface. [`odometry_filter.yaml`](src/mobile_bimanual_bringup/config/odometry_filter.yaml) tunes the reported odometry (estimated base motion). The supervised gate forwards `/cmd_vel` in `base_motion` without applying a speed cap.
- **Pedestal:** [`pedestal_openarm.launch.py`](src/mobile_bimanual_bringup/launch/pedestal_openarm.launch.py#L20-L53) sets the serial port, telemetry rate, timeout, and position filter. The ROS node sends an extension target in metres and exposes no speed setting. In the checked-in firmware, travel limits, sensor calibration, and up/down/stop timing are in [`main-test.cpp`](firmware/pedestal_controller/src/main-test.cpp#L14-L76), which [PlatformIO](firmware/pedestal_controller/platformio.ini#L21-L31) builds as `env:test`. Check which firmware is installed before making changes.
- **Bus, camera, and mounting settings:** [`config/can/`](config/can/) assigns interface names and [`can_up.sh`](scripts/can_up.sh) sets bitrates. Camera settings live in [`config/cameras/`](src/mobile_bimanual_bringup/config/cameras/); see the [camera guide](docs/CAMERAS.md) for launch options. The [robot model files](src/mobile_bimanual_description/urdf/) describe dimensions and mounting transforms.

Restart the affected launch after changing startup settings. Rebuild with `./scripts/build.sh` if the edited ROS files need to be reinstalled into the workspace. With supervised bringup running, check the loaded arm speed limit from another tmux pane:

```bash
ros2 param get /command_bridge max_velocity_rad_s
```

## Development without hardware

To use fake OpenArm hardware without CAN devices, start and enter the container from the host:

```bash
./scripts/dev up
./scripts/dev shell
```

Then run this inside the container:

```bash
ros2 launch mobile_bimanual_bringup openarm_fake.launch.py
```

For terminal/Neovim development use `./scripts/dev nvim`. VS Code users can open the repository and choose **Dev Containers: Reopen in Container**. Details: [`docs/DEVELOPMENT.md`](docs/DEVELOPMENT.md).

## Repository layout

```text
config/can/                       Persistent CAN device names
scripts/                          Host setup, container, build and recording helpers
firmware/pedestal_controller/      ESP32 pedestal control firmware
src/mobile_bimanual_bringup/       ROS launch/configuration
src/mobile_bimanual_description/   Pedestal and OpenArm URDF/Xacro
src/mobile_bimanual_hardware/      Pedestal ROS/serial driver
src/mobile_bimanual_control/       OpenArm command/control utilities
src/mobile_bimanual_interfaces/    Project ROS interfaces
src/mobile_bimanual_sim/           MuJoCo simulation
src/mobile_bimanual_teleop/        Teleoperation nodes and launches
tools/foxglove/                   Custom Foxglove tools
docs/                             Engineering and development notes
upstream.repos.lock               Pinned upstream dependencies
```

Other experimental packages may remain in the source tree; the setup above describes the current physical-robot workflow.

## Additional documentation

- [Development environment](docs/DEVELOPMENT.md)
- [OpenArm Classic CAN 2.0 notes](docs/CAN20_OPENARM_ROS2.md)
- [Visualization and MCAP recording](docs/DATA_VISUALIZATION_AND_RECORDING.md)
- [Code guidelines](docs/CODE_GUIDELINES.md)
