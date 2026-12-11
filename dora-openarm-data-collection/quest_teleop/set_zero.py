#!/usr/bin/env python3
"""Write the current pose of all 8 motors as their zero."""

import argparse
import sys
import time

# Importing common restarts the script inside the project environment if needed
import common
import numpy as np
import openarm_can as oa

# MIT-mode gains used to hold the pose while the zero is written (stiffness, damping).
# Seven values for J1-J7; the gripper has its own below.
KP = [300, 300, 150, 150, 40, 40, 30]
KD = [2.5, 2.5, 2.5, 2.5, 0.8, 0.8, 0.8]
GRIPPER_KP, GRIPPER_KD = 10.0, 0.9


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("-i", "--interface", default="can0")
    parser.add_argument("--no-fd", action="store_true", help="use classic CAN")
    parser.add_argument("--dry-run", action="store_true",
                        help="enable the motors without torque, read the pose, write nothing")
    parser.add_argument("-y", "--yes", action="store_true", help="skip the prompt")
    parser.add_argument("--max-dev-deg", type=float, default=3.0,
                        help="largest drift (deg) while holding before the zero is written")
    args = parser.parse_args()

    o, arm, grip = common.open_motors(args.interface, fd=not args.no_fd)

    # Measured angles (rad): a list of the 7 arm joints, and the gripper
    def poses():
        return ([m.get_position() for m in arm.get_motors()],
                grip.get_motors()[0].get_position())

    # Command the arm and gripper to stay at angles q and g
    def hold(q, g):
        arm.mit_control_all([oa.MITParam(KP[i], KD[i], q[i], 0.0, 0.0) for i in range(7)])
        grip.mit_control_all([oa.MITParam(GRIPPER_KP, GRIPPER_KD, g, 0.0, 0.0)])
        o.recv_all()

    common.enable_without_torque(o, arm, grip)

    q, g = poses()
    print("Current pose (deg): " + ", ".join(
        f"M{i + 1} {np.rad2deg(x):.1f}" for i, x in enumerate(q + [g])), flush=True)
    if not o.is_bus_healthy():
        common.release(o, "Bus not healthy; nothing written.")
        sys.exit(1)
    if args.dry_run:
        common.release(o, "Dry run; nothing written.")
        return
    if not args.yes and input("Type 'zero' to write this pose as zero: ").strip() != "zero":
        common.release(o, "Cancelled; nothing written.")
        sys.exit(1)

    # Hold the pose for 1 s and check it does not drift before changing the zero
    for _ in range(100):
        hold(q, g)
        time.sleep(0.01)
    q2, g2 = poses()
    # Largest change of any of the 8 motors since the hold started
    deviation = max(max(abs(np.array(q2) - np.array(q))), abs(g2 - g))
    print(f"Deviation while holding: {np.rad2deg(deviation):.2f} deg", flush=True)
    if deviation > np.deg2rad(args.max_dev_deg) or not o.is_bus_healthy():
        common.release(o, "Pose not stable; nothing written.")
        sys.exit(1)

    # Each motor, the gripper included, stores its current angle as 0, so all angles now
    # read 0 at this pose
    o.set_zero_all()
    o.recv_all()
    time.sleep(0.05)
    # Hold the new zero for 1 s, then read back the angles to confirm they are about 0
    for _ in range(100):
        hold([0.0] * 7, 0.0)
        time.sleep(0.01)
    q3, g3 = poses()
    print("After zero (deg): " + ", ".join(
        f"M{i + 1} {np.rad2deg(x):.2f}" for i, x in enumerate(q3 + [g3])), flush=True)
    common.release(o, "Zero written. Motors disabled.")


if __name__ == "__main__":
    main()
