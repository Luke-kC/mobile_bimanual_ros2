# Development workflow

The devcontainer is the primary build and development environment. Source code
is bind-mounted from the host, while ROS build products and editor state live in
Docker volumes.

## Prerequisites

Terminal users need:

- Docker Engine on Linux, or Docker Desktop on macOS
- The Dev Container CLI (`devcontainer`)
- Git

VS Code users need Docker and the Dev Containers extension. The standard
`.devcontainer/devcontainer.json` remains compatible with **Reopen in
Container**.

On Linux, `scripts/dev` automatically uses `.devcontainer/linux/devcontainer.json`,
which adds Docker host networking for SocketCAN hardware access. On macOS, it
uses `.devcontainer/devcontainer.json`, which keeps Docker Desktop networking
portable for editing, builds, fake hardware, and Foxglove.

## First-time terminal setup

From the repository root:

```bash
./scripts/dev up
```

This builds the image, imports pinned upstream sources, applies the project
workarounds, installs ROS dependencies, and builds the workspace. Later starts
reuse the image and the named build volumes.

Open a container shell:

```bash
./scripts/dev shell
```

Zsh shells automatically source ROS 2 Jazzy and the workspace overlay.
`scripts/dev shell` uses `TERM=xterm-256color` inside the container and forwards
`COLORTERM` when set, which keeps zsh colors and autosuggestions predictable
even when the host terminal's terminfo entry is not installed in the image.

## Neovim

When `~/.config/nvim` exists on the host, `scripts/dev` bind-mounts it into the
container. Open the workspace with:

```bash
./scripts/dev nvim
```

Only the configuration is shared with the host.

Mounts are fixed when Docker creates a container. If VS Code created the
container before `scripts/dev` added the Neovim mount, recreate it once:

```bash
./scripts/dev rebuild
```

## Zsh

My personal machine has `$ZDOTDIR`, so when `$ZDOTDIR` exists on the host, `scripts/dev` bind-mounts it at
`/home/ubuntu/.config/zsh`. If `ZDOTDIR` is unset, the launcher checks
`~/.config/zsh`. Shells opened by `scripts/dev shell`, `scripts/dev nvim`, and
their equivalents use that configuration automatically.

This makes aliases, completion, autosuggestions, syntax highlighting, keybindings, and the
prompt available inside the container, if they're set up for host zsh. Zsh history and completion cache use
container-specific Docker volumes; they persist across recreation but are not
mixed with host history.

The configuration is a live host mount, so edits or plugin updates made inside
the container also affect the host configuration. Host-specific aliases that
refer to paths such as `/home/{your_user_name}` or tools outside the container remain
defined but will only work where those dependencies exist.

## Tmux

After `./scripts/dev shell`, run this inside the container:

```zsh
./scripts/tmux-ros.sh
```

The script opens four panes with the ROS environment loaded, or reattaches to the existing session. Use a spare pane for commands while the launch runs.

## Regular development

Open the editor or additional shells as needed:

```bash
./scripts/dev nvim
./scripts/dev shell
```

After changing code, package metadata, or dependencies:

```bash
./scripts/build.sh
```

Run fake hardware headlessly:

```bash
ros2 launch mobile_bimanual_bringup openarm_fake.launch.py
```

In another tmux pane:

```bash
ros2 control list_controllers -c /leader/controller_manager
ros2 control list_hardware_components -c /leader/controller_manager -v
ros2 topic echo /joint_states --once
```

Start observability and connect Foxglove to `ws://localhost:8765`:

```bash
ros2 launch mobile_bimanual_bringup observability.launch.py
```

Fake bringup does not start RViz by default, which keeps it usable in a
headless container. `launch_rviz:=true` is available in a GUI-capable native
environment.

## Linux GUI forwarding

The Linux devcontainer forwards the host X11 socket and `/dev/dri` so ROS GUI
tools and MuJoCo windows can run from inside the container. This is Linux-only;
macOS and Docker Desktop continue to use `.devcontainer/devcontainer.json`.

Before creating or rebuilding the Linux container, allow local X11 clients on
the host:

```bash
xhost +SI:localuser:$USER
```

Then recreate the container so Docker applies the GUI and GPU mounts:

```bash
./scripts/dev rebuild
```

Run GUI commands from a container shell:

```bash
./scripts/dev shell
ros2 launch mujoco_ros2_control_demos 01_basic_robot.launch.py
```

NVIDIA Docker support is selected automatically when `scripts/dev` finds a
working NVIDIA driver, `nvidia-ctk`, and a generated CDI GPU spec. After setting
up the NVIDIA Container Toolkit/CDI on a desktop or laptop, rebuild normally:

```bash
./scripts/dev rebuild
```

On Ubuntu, if `apt` cannot find `nvidia-container-toolkit`, add NVIDIA's
container toolkit apt repository first. The source line must reference the
downloaded keyring; otherwise `apt update` can fail with `NO_PUBKEY` even when
the key file exists:

```bash
sudo apt-get install -y curl ca-certificates gpg
curl -fsSL https://nvidia.github.io/libnvidia-container/gpgkey \
  | sudo gpg --dearmor -o /usr/share/keyrings/nvidia-container-toolkit-keyring.gpg

curl -s -L https://nvidia.github.io/libnvidia-container/stable/deb/nvidia-container-toolkit.list \
  | sed 's#deb https://#deb [signed-by=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg] https://#g' \
  | sudo tee /etc/apt/sources.list.d/nvidia-container-toolkit.list >/dev/null

sudo apt-get update
sudo apt-get install -y nvidia-container-toolkit
sudo nvidia-ctk cdi generate --output=/etc/cdi/nvidia.yaml
nvidia-ctk cdi list
```

`nvidia-ctk cdi list` should include `nvidia.com/gpu=all`. Verify Docker can
see the GPU before rebuilding the devcontainer:

```bash
docker run --rm --device=nvidia.com/gpu=all nvidia/cuda:12.6.0-base-ubuntu22.04 nvidia-smi
```

For troubleshooting, force the NVIDIA-specific config with:

```bash
DEVCONTAINER_NVIDIA=1 ./scripts/dev rebuild
```

Or force the standard Linux config with:

```bash
DEVCONTAINER_NVIDIA=0 ./scripts/dev rebuild
```

On hybrid laptops with an AMD integrated GPU and NVIDIA discrete GPU, the
standard Linux container uses `/dev/dri`, which is usually the integrated GPU
path. The NVIDIA-specific config also adds `--device=nvidia.com/gpu=all` and
NVIDIA runtime environment variables. If container creation fails with `failed
to discover GPU vendor from CDI`, use the standard Linux container or fix the
host NVIDIA Container Toolkit setup.

When the Dockerfile or devcontainer configuration changes:

```bash
./scripts/dev rebuild
```

## Linux hardware

Use [Normal startup](../README.md#normal-startup-after-initial-setup) for the full robot. The Linux devcontainer uses host networking to access `can_arm_r`, `can_arm_l`, and `can_tracer`.

### Check CAN or pedestal access

If bringup reports a CAN error, check that all three interfaces are up and have a maximum transmission unit (MTU) of 16:

```bash
ip -details link show can_arm_r
ip -details link show can_arm_l
ip -details link show can_tracer
```

If `/dev/pedestal` is missing in the container, check for `/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0` on the host. If you use a different adapter, check the device mapping in `scripts/dev`.

### Diagnose the arms and pedestal without the Tracer

For arm and pedestal diagnostics, use this launch in place of supervised bringup. It starts the arms, pedestal, visualization, and joint-state publishers without the Tracer or the command gate.

```bash
ros2 launch mobile_bimanual_bringup pedestal_openarm.launch.py use_fake_hardware:=false
```

Check the controller and feedback topics from another tmux pane:

```bash
ros2 control list_controllers -c /leader/controller_manager
ros2 topic echo /pedestal/joint_states --once
ros2 topic echo /pedestal/position_valid --once
ros2 topic echo /joint_states --once
```

To request a pedestal stop:

```bash
ros2 service call /pedestal/stop std_srvs/srv/Trigger '{}'
```

## macOS

Use `./scripts/dev up`, `./scripts/dev shell`, and `./scripts/dev nvim` for
editing, builds, tests, fake hardware, and Foxglove. Docker Desktop runs a
Linux VM and does not expose macOS hardware as Linux SocketCAN interfaces, so
direct `can0`/`can1` hardware operation is not supported.

Hardware tests from a Mac is not really supported, since I don't have a Mac. I would suggest running on a lab laptop (if we have one) or from the Jetson when we eventually set that up.

## Native-host fallback

The existing Ubuntu 24.04 workflow is retained until real-hardware operation
has been verified in the devcontainer:

```bash
./scripts/setup_host.sh
source /opt/ros/jazzy/setup.zsh
./scripts/import_upstream.sh
./scripts/patch_openarm_can20.sh
./scripts/patch_openarm_bringup.sh
./scripts/build.sh
source install/setup.zsh
```

Build products created natively and in the devcontainer are not interchangeable.
Clean `build`, `install`, and `log` before changing between those workflows in
the same checkout.

## Container lifecycle

```bash
./scripts/dev up
./scripts/dev rebuild
./scripts/dev stop
```

`stop` stops and removes devcontainers belonging to the current checkout, which
frees their Docker names for the next start. Docker volumes remain available for
the next start.
