# SEW / Meta Quest 3 teleoperation — ROS 2 Jazzy

This integration uses the installed Euler-Rodrigues-Lab `openarm_teleop`
solver, **not** its direct SocketCAN driver. Keep `~/openarm_teleop` separate
from the ROS 2 workspace. The Python environments are isolated (the SEW uv
environment may use Python 3.14; Jazzy uses Python 3.12).

## One-time setup

- Have a tested `~/openarm_teleop` checkout and licensed `geo_kin`
  provisioning, with XR extras installed (`uv sync --extra devices --inexact`).
  Stop any previous standalone SEW demo to free XR port 8080.
- From ROS workspace root: `colcon build --symlink-install --packages-up-to mobile_bimanual_teleop mobile_bimanual_bringup`.
- Source `/opt/ros/jazzy/setup.zsh` and `install/setup.zsh` from zsh in both terminals.
- Quest 3 XR Robot Teleop client points at the laptop Wi-Fi IP, port `8080`.
- **Do not run the upstream SEW `--hardware` mode or a second motor commander** alongside ROS `ros2_control`.

## Launch — two terminals

Terminal 1 (existing robot, physical hardware):

```sh
ros2 launch mobile_bimanual_bringup supervised_robot.launch.py use_fake_hardware:=false
```

Terminal 2 (the new integration):

```sh
ros2 launch mobile_bimanual_teleop sew_teleop.launch.py
```

Override the SEW checkout path if necessary:

```sh
ros2 launch mobile_bimanual_teleop sew_teleop.launch.py sew_dir:="$HOME/openarm_teleop" xr_port:=8080
```

The second launch does the following, without an additional operator command:

1. Load licensed solver and its actual `session.default_q` ready pose (no CAN access).
2. Wait for measured joint state, running supervisor, and command bridge.
3. Request the existing `/mobile_bimanual/set_operating_mode` service to enter `manipulation`.
4. Move both arms gradually toward the ready pose **using the current command bridge**; wait for 0.06 rad measured agreement (0.5 s stable).
5. Start XR receiver on port 8080, wait for valid Quest frames, then issue regular solver targets.

No extra timed SEW-to-hardware transition is added. The command bridge's
existing velocity/target-step/tracking-error constraints still apply.

## Source, target, and hardware authority

```
Quest 3 (Wi-Fi) -> XRT -> licensed SEW solver (separate uv Python)
    | 127.0.0.1 UDP, 18778 -> 18777 (loopback only)
    v
mobile_bimanual_teleop/sew_bridge (ROS 2)
    -> /mobile_bimanual/sew/joint_intent     [raw solver, recording]
    -> /mobile_bimanual/leader/joint_targets [bounded input to bridge]
    -> command_bridge (rate / position / tracking limits)
    -> /leader/*_forward_position_controller/commands
    -> command_gate (only in manipulation mode)
    -> /hardware/leader/*_forward_position_controller/commands
    -> OpenArm ros2_control
```

Grippers are prismatic `finger_joint1`, meters in [0, 0.044]. We preserve
SEW's existing `max(0, min(.044, gripper_val - .01))` mapping, then limit per
sample. The command gate validates gripper commands and remaps their trajectory
topics into the guarded `/hardware/...` path. Verify finger directions at low
speed for each physical gripper before a demonstration.

The `config/recording/topics.yaml` manifest includes optional raw SEW intent,
bounded ROS joint requests, and authorized gripper commands.

### Simple gripper position setpoints

SEW gripper commands advance from the previous command, initialized from fresh
measured finger position. They do not restart a 2 mm move from measured position
on every update. Each SEW gripper message is a single **zero-time position
setpoint** (`time_from_start = 0`, zero header stamp), applied on the next
trajectory-controller update. Only the wrapper ramps the requested position;
there is no additional 100 ms controller ramp. This does not make physical
movement instantaneous or establish that a motor has sufficient drive to move.

The same controller/topic interfaces remain in use. Their existing `splines`
and desired-state interpolation settings still support other timed clients, but
do not interpolate a single zero-time SEW point. The gate accepts immediate
points and existing short timed trajectories (0 through 250 ms), subject to the
same operating-mode and position validation. Its mode-exit gripper holds also
use zero-time measured-position setpoints to cancel an old request promptly.

Restart both the gate and SEW to load the zero-time change: with the robot
parked/supported and the workspace clear, restart the hardware launch, then SEW.
An old gate rejects zero-time messages, so restarting SEW alone is insufficient.
With fresh feedback and valid tracking, a stationary finger is not itself a
fault: the jaws may be gripping an object. The wrapper continues publishing the
held position command so the motor's MIT position/velocity feedback supplies
holding torque. The following gripper-only machinery has been removed:
stall timers, progress thresholds, measured tracking-error aborts, and the 4 mm
measured-relative command cap. Arm tracking/error protection is unchanged.

The ROS bridge parameters/defaults are:

| Parameter | Default | Purpose |
| --- | --- | --- |
| `gripper_max_step_m` | 0.002 | At most 2 mm per 20 ms; shorter intervals scale down, late callbacks do not catch up |
| `gripper_goal_tolerance_m` | 0.003 | Hold the last command once within 3 mm of the requested position; ignore smaller target changes |

The deadband compares requested position to the previous **command**, not to
measured contact position. It therefore does not rebase the hold onto an object
and remove gripping torque. Larger target changes resume the same rate-limited
ramp. Valid measured position is used to initialize the command on startup or
after a mode/fault reset, not to limit how far it can advance toward a target.

Missing/stale or out-of-range feedback and malformed targets still abort SEW and
request `no_motion`. No gripper or arm target batch is published on that fault
tick. Mode exit and faults discard remembered commands. Removing the old
gripper-only parameters does not disable the worker/target-stream watchdogs.

**Force warning:** there is no software contact-force control or stall stop.
Without the old 4 mm cap, a blocked finger can have a much larger sustained
position error and therefore higher MIT-mode torque. No integral windup does
not imply safe contact force or continuous motor temperature. Motor gains and
hardware torque/current limits are unchanged and must be qualified for the
gripper; do not use hands as test objects. These defaults are not a force-safety
guarantee. A frozen-feedback mock test verifies command behavior, not safe force.

## Safety and faults

- The licensed retarget solver is initialized with `collision_avoidance=True`.
  This is not whole-robot or environment collision protection.
- Joint targets validated against the repository's OpenArm v1.0 limits;
  no retargeted target is silently clipped to make it pass.
- The existing ROS bridge is configured with a **0.35 s target watchdog**
  in supervised bringup;
  if target publications stop, outstanding motion is cancelled and measured
  positions become hold targets. The watchdog is intentionally enabled in
  `supervised_robot.launch.py` only. Plain `control.launch.py` defaults to a
  disabled watchdog so existing one-shot control workflows remain unchanged.
- If XR frames disappear for 0.25 s after teleop starts, SEW stops; the
  robot holds and **must be restarted** to resume teleoperation.
- If the operating mode changes away from manipulation, the adapter stops.
- Adapter faults request `no_motion` (the gate sends measured-position holds
  on mode exit), when ROS services/feedback are available.
- An ordinary process crash or power loss cannot guarantee an active stop;
  **keep the physical E-stop and a clear workspace**.
- The ROS2 command bridge is still a best-effort userspace controller, not a
  safety-rated device. Its watchdog helps with software failures but cannot
  replace an independent hardware stop.
- Startup can move the real arms. Ensure the arm workspace is clear, and
  initially test with a second observer and E-stop available.

## Parking

With hardware bringup still running and fingers/objects clear:

```sh
ros2 run mobile_bimanual_control park_robot
```

Parking takes exclusive ownership of the public arm and gripper command topics,
moves the arms to joint zero, and closes both grippers toward a zero-metre
setpoint. Grippers use immediate, command-relative position steps of at most
2 mm per 20 ms; arm/gripper publications run at no more than 50 Hz. It reports
success only after the arms settle and both measured finger positions are within
5 mm of closed, with both gripper commands at zero, for the settling interval.

Remove held objects before parking. If an object prevents closure or feedback
is missing/invalid, parking does not claim success (it times out or fails).
The command restores `no_motion` on exit, including failure. Keep the main
launch running; parking is not a torque-off or mechanically-supported guarantee.

## Validation on your robot (required)

These checks have **not** been run on physical hardware by the patch author.

1. `ros2 control list_controllers -c /leader/controller_manager` shows both
   forward-position arm controllers and both gripper controllers `active`.
2. Launch the two terminals; verify mode changes to manipulation and both
   arms reach the solver-provided ready pose without rejected targets or a
   tracking-error fault. Check `ros2 topic echo /mobile_bimanual/operating_mode`.
3. With a clear workspace, move one Quest hand slightly and confirm the
   corresponding **physical** arm, correct joint mapping and direction.
4. Repeat for the second arm, and verify each gripper carefully.
5. Stop Quest streaming and verify hold / fail-closed behavior. Restart the
   second terminal; targets must not resume without restarting the worker.
6. Change mode away from manipulation; verify the robot holds and SEW exits.
7. `ros2 topic echo /mobile_bimanual/sew/joint_intent` and an MCAP test confirm
   raw intent is recorded independently from applied arm position commands.

**Known limitation:** `rclpy`, the actual OpenArm controller, and the licensed
solver are not available in the build environment used to generate this patch.
Only code syntax and pure-Python tests have been executed there. ROS launch,
controller topic remaps, and physical motion **must be verified on your laptop**.

For standalone devcontainer provisioning (including Jetson ARM64 wheels), see
[`SEW_CONTAINER_SETUP.md`](SEW_CONTAINER_SETUP.md).
