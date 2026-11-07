#!/usr/bin/env python3
"""Run the licensed SEW solver in its own uv environment, without CAN access.

All robot feedback comes from ROS; all solver targets go to the ROS-side gate.
This executable NEVER imports openarm_can or directly commands the motors.
"""

from __future__ import annotations

import argparse
import signal
import socket
import sys
import threading
import time

from openarm_teleop.session import make_session
from xrt_devices.integrations.geo_kin import XRDeviceAdapter

HOST = "127.0.0.1"
ROS_PORT = 18777
SEW_PORT = 18778

# Deliberately duplicated here: this is a standalone Python 3.14 program. The
# ROS package lives in Python 3.12 and is not importable in this environment.
from json import dumps, loads

import numpy as np


def encode(packet):
    return dumps(
        {"v": 1, **packet}, allow_nan=False, separators=(",", ":")
    ).encode()


def decode(data):
    p = loads(data)
    if not isinstance(p, dict) or p.get("v") != 1:
        raise ValueError("protocol version mismatch")
    return p


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--xr-port", type=int, default=8080)
    p.add_argument("--tracking-delay-s", type=float, default=3.0)
    args = p.parse_args()
    if not 1 <= args.xr_port <= 65535:
        p.error("invalid XR port")
    if not 0.0 <= args.tracking_delay_s <= 30.0:
        p.error("tracking delay must be in [0, 30] seconds")
    session = make_session(collision_avoidance=True)
    ready = {
        side: [float(x) for x in session.default_q[side]]
        for side in ("right", "left")
    }
    print("SEW ready pose from licensed solver:", ready, flush=True)

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((HOST, SEW_PORT))
    sock.setblocking(False)
    destination = (HOST, ROS_PORT)
    keep_running = True

    def shutdown(_sig, _frame):
        nonlocal keep_running
        keep_running = False

    signal.signal(signal.SIGTERM, shutdown)
    signal.signal(signal.SIGINT, shutdown)
    latest_state = None
    state_received_at = 0.0
    count = 0
    xr = None
    started = False
    first_frame = False
    missing_since = None
    tracking_since = None
    next_countdown_log = 0.0
    next_tick = time.monotonic()
    failure = False
    # XR server startup/get_frame can block before the first solver target.
    # Keep liveness independent of that work; after the first target, the ROS
    # bridge still enforces its separate target-stream timeout.
    heartbeat_stop = threading.Event()

    def heartbeat():
        packet = encode({"kind": "hello", "ready": ready})
        while not heartbeat_stop.is_set():
            try:
                sock.sendto(packet, destination)
            except OSError:
                return
            heartbeat_stop.wait(0.1)

    heartbeat_thread = threading.Thread(target=heartbeat, daemon=True)
    heartbeat_thread.start()
    try:
        while keep_running:
            now = time.monotonic()
            for _ in range(10):
                try:
                    data, addr = sock.recvfrom(4096)
                except BlockingIOError:
                    break
                if addr != destination:
                    continue
                try:
                    packet = decode(data)
                except (ValueError, TypeError):
                    continue
                if packet.get("kind") != "state":
                    continue
                latest_state, state_received_at = packet, now
            if now - state_received_at > 0.6:
                if first_frame:
                    raise RuntimeError("ROS joint feedback/status stopped")
                time.sleep(0.02)
                continue
            phase = latest_state.get("phase")
            if phase in ("fault", "stopped"):
                raise RuntimeError(
                    "ROS adapter stopped: "
                    + str(latest_state.get("reason", phase))
                )
            if phase != "tracking":
                time.sleep(0.02)
                continue
            feedback = latest_state.get("q")
            if not isinstance(feedback, dict):
                raise RuntimeError("ROS feedback missing")
            if not started:
                xr = XRDeviceAdapter(
                    host="0.0.0.0", port=args.xr_port, record_data=False
                )
                started = True
                print(
                    f"Ready pose reached. Waiting for Quest 3 on port {args.xr_port}...",
                    flush=True,
                )
            frame = xr.get_frame()
            if frame is None:
                if not first_frame and tracking_since is not None:
                    tracking_since = None
                    print(
                        "Quest tracking interrupted during countdown; restarting on next valid frame.",
                        flush=True,
                    )
                if first_frame:
                    if missing_since is None:
                        missing_since = now
                    elif now - missing_since >= 0.25:
                        raise RuntimeError("XR tracking lost; restart required")
                # No targets without a tracked frame: ROS target watchdog will hold.
            else:
                if not first_frame:
                    if tracking_since is None:
                        tracking_since = now
                        next_countdown_log = now
                        print(
                            f"Quest tracking detected; {args.tracking_delay_s:.0f}s until teleoperation. "
                            "Move hands to starting positions.",
                            flush=True,
                        )
                    elapsed = now - tracking_since
                    if elapsed < args.tracking_delay_s:
                        if now >= next_countdown_log:
                            print(
                                f"SEW starts in {max(0.0, args.tracking_delay_s - elapsed):.1f}s",
                                flush=True,
                            )
                            next_countdown_log = now + 1.0
                        # Keep the robot at the ready pose. No solver targets yet.
                        next_tick += 1 / 60
                        time.sleep(max(0, next_tick - time.monotonic()))
                        continue
                    # Establish the solver's reference from the latest ROS feedback,
                    # immediately before solving the current tracked frame.
                    session.reset(
                        np.asarray(feedback["right"], dtype=float),
                        np.asarray(feedback["left"], dtype=float),
                    )
                    print(
                        "Countdown complete; SEW teleoperation started.",
                        flush=True,
                    )
                    first_frame = True
                missing_since = None
                out = session.solve(
                    frame,
                    engaged=True,
                    q_current_right=feedback["right"],
                    q_current_left=feedback["left"],
                )
                q_right = getattr(out, "q_goal_right", None)
                q_left = getattr(out, "q_goal_left", None)
                if q_right is not None and q_left is not None:
                    sock.sendto(
                        encode(
                            {
                                "kind": "target",
                                "seq": count,
                                "q": {
                                    "right": [float(x) for x in q_right],
                                    "left": [float(x) for x in q_left],
                                },
                                "g": {
                                    "right": (
                                        None
                                        if getattr(
                                            out, "right_gripper_val", None
                                        )
                                        is None
                                        else float(out.right_gripper_val)
                                    ),
                                    "left": (
                                        None
                                        if getattr(
                                            out, "left_gripper_val", None
                                        )
                                        is None
                                        else float(out.left_gripper_val)
                                    ),
                                },
                            }
                        ),
                        destination,
                    )
                    count += 1
            next_tick += 1 / 60
            time.sleep(max(0, next_tick - time.monotonic()))
            if next_tick < time.monotonic() - 0.2:
                next_tick = time.monotonic()
    except (KeyboardInterrupt, RuntimeError) as exc:
        print(f"SEW stopped: {exc}", file=sys.stderr, flush=True)
        failure = True
    finally:
        heartbeat_stop.set()
        heartbeat_thread.join(timeout=1.0)
        try:
            sock.sendto(encode({"kind": "abort"}), destination)
            time.sleep(0.30)  # Allow the ROS gate to close before worker exits.
        except OSError:
            pass
        if xr is not None:
            xr.cleanup()
        sock.close()
    return 1 if failure else 0


if __name__ == "__main__":
    raise SystemExit(main())
