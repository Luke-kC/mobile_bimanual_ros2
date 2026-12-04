# SEW / Meta Quest 3 teleoperation — ROS 2 Jazzy

SEW uses the licensed `openarm_teleop` solver in a separate container Python
environment. ROS 2 `ros2_control` retains control of the motors. Keep the
upstream SEW `--hardware` mode and other direct motor clients stopped.

## Set up and start SEW

Use the [SEW container setup guide](SEW_CONTAINER_SETUP.md) to install and
verify the solver. Follow [Normal startup](../README.md#normal-startup-after-initial-setup)
for the launch commands and the hand-position countdown.

Point the Quest 3 XR Robot Teleop client at the robot host’s Wi-Fi IP address
and port `8080`. Stop any standalone SEW demo using that port first. If you
change `xr_port` on the SEW launch, use the same port on the Quest. The
`sew_dir` launch argument selects a different solver checkout if needed.

## What happens at startup

1. **Load the ready pose.** The worker reads `session.default_q` from the solver.
2. **Wait for robot feedback.** The bridge checks measured joint state, supervisor status, and command-bridge feedback.
3. **Enter manipulation mode.** The bridge requests `manipulation` through `/mobile_bimanual/set_operating_mode`.
4. **Move to the ready pose.** SEW limits each homing target step to `0.06 rad` by default. Both arms must stay within `0.20 rad` of their target at every joint for at least `0.5 s`.
5. **Wait for Quest tracking.** The worker starts the receiver after the arms reach the ready pose. Valid tracking starts the default 3-second countdown. If tracking drops during the countdown, the next valid frame restarts it.

The supervised command bridge applies its velocity, target-step, and
tracking-error limits throughout the move to the ready pose and live teleoperation.

## Command flow and recording

The solver sends Quest-derived targets to the SEW bridge. Arm targets go through the supervised command bridge, then the command gate. Gripper targets go directly to the gate, which forwards commands only in `manipulation`.

The [recording manifest](../config/recording/topics.yaml) lists raw solver intent (`/mobile_bimanual/sew/joint_intent`), bounded joint targets, and authorized hardware commands as separate optional topics.

## Gripper behavior

- **Target range:** `0–44 mm` of finger travel; `0 mm` is closed.
- **Command ramp:** SEW starts from measured position, then advances from the last command by at most `2 mm` per `20 ms`. It holds the last command within `3 mm` of the requested target. The controller applies each setpoint on its next update.
- **Grip force:** A blocked gripper can keep applying torque. SEW has no contact-force control or stall stop. Keep fingers clear when testing.

## Safety and faults

- **Workspace:** The arms can move at startup. Keep the workspace clear and the physical E-stop within reach. Solver collision avoidance does not cover the whole robot or its surroundings.
- **Target timeout:** After `0.35 s` without fresh arm targets, the supervised command bridge uses measured positions as hold targets.
- **Tracking or feedback loss:** After teleop starts, `0.25 s` without valid Quest frames stops SEW. Missing or invalid robot feedback also stops SEW. On a fault, the bridge requests `no_motion` when the service is available. Restart SEW to resume.

## Parking

Leave the supervised robot running. Remove held objects and keep fingers clear, then run:

```sh
ros2 run mobile_bimanual_control park_robot
```

Parking moves the arms to joint zero and closes both grippers. It reports success once the arms settle and both grippers are within `5 mm` of closed. On exit, it requests `no_motion`; the motors may still hold torque.

## Verify on the robot

1. **Check controllers.** Run `ros2 control list_controllers -c /leader/controller_manager` and confirm both arm and both gripper controllers are `active`.
2. **Check startup and controls.** Confirm the mode changes to `manipulation` and both arms reach the ready pose. Test each arm and gripper separately with small movements.
3. **Check stopping.** Confirm that losing Quest tracking or leaving `manipulation` stops SEW and the arms hold. Restart SEW to resume.
