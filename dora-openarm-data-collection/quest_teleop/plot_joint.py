#!/usr/bin/env python3
"""Plot the commanded and measured angle of one joint from a CSV log."""

import argparse
import csv
import pathlib

import common
import matplotlib

matplotlib.use("Agg")  # draw to a file only, no window

import matplotlib.pyplot as plt
import numpy as np


def main():
    parser = argparse.ArgumentParser(description="Plot commanded vs measured joint angle")
    parser.add_argument("log", type=pathlib.Path, nargs="?",
                        help="CSV log (default: newest waypoints_*.csv in quest_teleop/results)")
    parser.add_argument("--joint", type=int, default=1, choices=range(1, 9),
                        help="1-7 are J1-J7, 8 is the gripper")
    args = parser.parse_args()
    logs = sorted(common.RESULTS.glob("waypoints_*.csv"))
    if args.log is None and not logs:
        parser.error(f"no waypoints_*.csv in {common.RESULTS}; pass the log file")
    path = args.log or logs[-1]

    with path.open() as f:
        rows = list(csv.DictReader(f))
    t = np.array([float(r["time"]) for r in rows])
    command = np.array([float(r[f"command{args.joint}"]) for r in rows])
    measured = np.array([float(r[f"measured{args.joint}"]) for r in rows])
    error = command - measured

    # Top: both angles over time. Bottom: the difference between them.
    fig, (top, bottom) = plt.subplots(2, 1, sharex=True, figsize=(10, 6),
                                      height_ratios=[2, 1])
    top.plot(t, command, label="commanded")
    top.plot(t, measured, label="measured")
    top.set_ylabel("angle (deg)")
    top.set_title(f"Joint {args.joint}")
    top.legend()
    bottom.plot(t, error)
    bottom.set_ylabel("error (deg)")
    bottom.set_xlabel("time (s)")
    output = path.with_name(f"{path.stem}_J{args.joint}.png")
    fig.tight_layout()
    fig.savefig(output, dpi=150)
    print(f"mean |error| {np.abs(error).mean():.2f} deg, "
          f"max |error| {np.abs(error).max():.2f} deg")
    print(f"saved {output}")


if __name__ == "__main__":
    main()
