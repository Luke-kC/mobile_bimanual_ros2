# Set up SEW in the ROS 2 dev container

The container installs the pinned SEW checkout in `/home/ubuntu/openarm_teleop`. SEW uses its own Python 3.12 environment, separate from ROS 2 Jazzy.

## One-time preparation on the host

From the repository root, create a private directory:

```bash
mkdir -p .sew_private
chmod 700 .sew_private
```

Copy the licensed bundle for your computer into `.sew_private/`:

- **x86-64 Linux:** `geo_kin-robot-danger-lab-2027-09-17.zip`
- **ARM64 Jetson:** `geo_kin-robot-danger-lab-openarm-jetson-arm64-2027-09-17.zip`

Keep the bundle and generated license out of Git. The supplied licenses expire September 17, 2027.

## Install and verify

The first `./scripts/dev up` installs SEW and provisions the solver if it finds the matching bundle. If the container already exists or you add the bundle later, run `bash scripts/setup_sew.sh` from `/workspace` inside the container.

In the container, check that the solver can open an OpenArm session:

```bash
GEO_KIN_LICENSE=/workspace/.sew_private/geo_kin_license.toml \
  /home/ubuntu/openarm_teleop/.venv/bin/python -c \
  'import geo_kin; geo_kin.RetargetSession(robot="openarm"); print("Solver OK")'
```

Once it prints `Solver OK`, follow [Normal startup](../README.md#normal-startup-after-initial-setup). Point the Quest at the robot host’s reachable IP address and port `8080`.

## Jetson caveats

Jetson setup has not been verified end to end. Check JetPack, the NVIDIA runtime, USB and CAN access, and SEW on the device. The container skips the bundled x86-only ZED SDK installer on ARM64; install a Jetson-compatible SDK separately if needed.
