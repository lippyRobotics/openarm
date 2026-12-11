#!/usr/bin/env python3
"""A3: open and close the gripper for several cycles and record command vs measured angle."""

import argparse
import pathlib
import sys

# Make quest_teleop/common.py importable
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent / "quest_teleop"))

import common
import numpy as np

RESULTS = pathlib.Path(__file__).resolve().parent / "results"


def main():
    parser = argparse.ArgumentParser(description="A3: gripper open-close cycles")
    parser.add_argument("-i", "--interface", default="can0")
    # Gripper angles: open is negative, closed is 0; -60 is the open stop
    parser.add_argument("--open", type=float, default=-45.0, help="deg")
    parser.add_argument("--closed", type=float, default=0.0, help="deg")
    parser.add_argument("--cycles", type=int, default=3, help="open-close cycles")
    parser.add_argument("--dwell", type=float, default=1.5, help="s")
    parser.add_argument("-y", "--yes", action="store_true", help="skip the prompt")
    args = parser.parse_args()
    if not -60 <= args.open < args.closed <= 0 or args.cycles < 1:
        parser.error("need -60 <= --open < --closed <= 0 and --cycles >= 1")

    arm = common.open_arm(args.interface)
    common.confirm(args.yes)
    log = common.Log("gripper", RESULTS)
    results = []  # one (cycle, state, commanded deg, measured deg) row per move

    def body():
        for cycle in range(1, args.cycles + 1):
            for name, angle in (("open", args.open), ("closed", args.closed)):
                # Keep the arm joints at zero and change only the gripper (index 7)
                target = common.HOME.copy()
                target[7] = np.deg2rad(angle)
                verb = "OPENING" if name == "open" else "CLOSING"
                print(f"cycle {cycle}/{args.cycles}: fingers should be {verb}", flush=True)
                # Only the gripper moves, so the move takes common.move's 1 s minimum
                common.move(arm, target, 1.0, log, f"{cycle} {name}")
                common.hold(arm, args.dwell, log, f"{cycle} {name}")
                # After the dwell the fingers have settled, so this is the open/closed reading
                measured = np.rad2deg(arm.latest_state["qpos"][7])
                results.append((cycle, name, angle, measured))

    common.session(arm, body)

    # Table of commanded and measured values, printed and saved next to the CSV log
    lines = ["cycle  state   command(deg)  measured(deg)"]
    lines += [f"{c:5d}  {n:6s}  {a:12.1f}  {m:13.1f}" for c, n, a, m in results]
    summary = log.path.with_suffix(".txt")
    summary.write_text("\n".join(lines) + "\n")
    print("\n".join(lines))
    print(f"Log: {log.path}\nSummary: {summary}")


if __name__ == "__main__":
    main()
