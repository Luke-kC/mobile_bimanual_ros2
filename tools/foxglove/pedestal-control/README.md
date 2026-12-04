# Pedestal Control for Foxglove

## Install the panel

On the computer running Foxglove Desktop, run these commands from `tools/foxglove/pedestal-control/`:

```bash
npm ci
npm run local-install
```

Open or reload Foxglove Desktop, then add the **Pedestal Control** panel.

## Use the panel

1. **Connect to the robot.** Follow [Normal startup](../../../README.md#normal-startup-after-initial-setup) and connect Foxglove to the live bridge.
2. **Select `height_adjust`.** The supervised robot accepts pedestal movement commands only in this mode.
3. **Set the target and click Move.** The slider spans `0–418 mm`. The current firmware accepts `10–408 mm`, inclusive, and rejects targets outside that range. Moving the slider alone does not send a command.

Check **Current position** to confirm movement. A “Move command sent” message confirms the panel sent the target, not that the firmware accepted it. Use **Stop** to stop movement and **Reset Fault** after resolving the cause.
