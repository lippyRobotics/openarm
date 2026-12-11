#!/usr/bin/env python3
"""A1: show the arm profile and live joint angles, move, stop on Enter, then return to zero."""

import argparse
import pathlib
import sys
import time

# Make quest_teleop/common.py importable
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent / "quest_teleop"))

import common
import numpy as np

RESULTS = pathlib.Path(__file__).resolve().parent / "results"


# Print the active arm, gripper and hardware profile
def show_profile(arm, interface):
    config = arm.config
    print(f"Arm: OpenArm v1, {arm.arm_side}, {interface}")
    print(f"Profile: {common.CONFIG}")
    motors = zip(config.get_send_ids(), config.get_recv_ids(), config.get_motor_types())
    for i, (send, recv, kind) in enumerate(motors, 1):
        name = "gripper" if i == 8 else f"J{i}"
        print(f"  {name:8s}send 0x{send:02x}  recv 0x{recv:02x}  {kind}")
    print(f"Gripper mode: {'POS_FORCE' if arm.gripper_posforce else 'MIT'}")


def main():
    parser = argparse.ArgumentParser(description="A1: start, stop and reset")
    parser.add_argument("-i", "--interface", default="can0")
    parser.add_argument("--file", type=pathlib.Path, default=common.WAYPOINTS)
    parser.add_argument("--speed", type=float, default=4.0, help="deg/s")
    parser.add_argument("--watch", type=float, default=5.0,
                        help="seconds of feedback before motion")
    parser.add_argument("-y", "--yes", action="store_true")
    args = parser.parse_args()

    # The motion to interrupt is the move to the first saved waypoint
    target = common.load_waypoints(args.file)[0]
    arm = common.open_arm(args.interface)
    show_profile(arm, args.interface)

    # Column titles for the joint angle rows
    header = "  ".join(f"{n:>7s}" for n in [*[f"J{i}" for i in range(1, 8)], "grip"])
    print(f"\nLive joint feedback (deg), motors disabled:\n{header}")
    # Motors are still off here, so the angles change only if a joint is moved by hand
    for _ in range(int(args.watch * 2)):
        print(common.degrees(arm.fetch_position()), flush=True)
        time.sleep(0.5)

    common.confirm(args.yes)
    log = common.Log("a1", RESULTS)
    speed = np.deg2rad(args.speed)

    # The demo: move toward the target, stop on Enter, hold, then return to zero on Enter
    def body():
        common.flush_input()
        print(f"\nMoving slowly. Press Enter to stop.\n{header}")
        finished = common.move(arm, target, speed, log, "move",
                               stop=common.enter_pressed, show=True)
        print("Reached the target." if finished else "STOPPED by operator.")
        common.flush_input()
        print("Holding. Press Enter to return to the zero pose.")
        # Keep commanding the current position so the arm stays put while waiting
        while not common.enter_pressed():
            common.hold(arm, 0.1, log, "stopped")
        print(f"Returning to the zero pose.\n{header}")
        common.move(arm, common.HOME, speed, log, "return", show=True)
        common.hold(arm, 1.0, log, "home")
        print(f"At zero:\n{common.degrees(arm.latest_state['qpos'])}")

    common.session(arm, body)
    print(f"Log: {log.path}")


if __name__ == "__main__":
    main()
