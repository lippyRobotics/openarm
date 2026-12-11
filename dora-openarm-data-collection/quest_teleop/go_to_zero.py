#!/usr/bin/env python3
"""Move the arm to its stored zero pose."""

import argparse
import sys
import time

# Importing common restarts the script inside the project environment if needed
import common
import numpy as np
import openarm_can as oa

# MIT-mode gains for motors that move: stiffness (KP) and damping (KD) per motor, gripper last
KP = [150.0, 150.0, 80.0, 80.0, 40.0, 40.0, 30.0, 10.0]
KD = [2.5, 2.5, 2.0, 2.0, 0.8, 0.8, 0.8, 0.9]
# Gains for motors that are held in place when --joints selects only some
# (stiffer than KP for J1-J4, the same for the rest)
HOLD_KP = [300.0, 300.0, 150.0, 150.0, 40.0, 40.0, 30.0, 10.0]
# Abort the move if any motor's torque (Nm) exceeds its limit, e.g. the arm hit something
TORQUE_ABORT = [30.0, 30.0, 12.0, 12.0, 4.0, 3.0, 3.0, 2.0]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("-i", "--interface", default="can0")
    parser.add_argument("--no-fd", action="store_true", help="use classic CAN")
    parser.add_argument("--joints", default="1,2,3,4,5,6,7,8",
                        help="motors to move: 1-7 are J1-J7, 8 is the gripper; the rest are held")
    parser.add_argument("--speed", type=float, default=15.0,
                        help="speed of the farthest joint, deg/s")
    parser.add_argument("--dry-run", action="store_true",
                        help="enable the motors without torque, print the plan, move nothing")
    parser.add_argument("-y", "--yes", action="store_true", help="skip the prompt")
    args = parser.parse_args()

    try:
        moving = {int(x) for x in args.joints.split(",")}
    except ValueError:
        sys.exit("--joints takes a comma-separated list of motor numbers")
    if not moving or not moving <= set(range(1, 9)) or args.speed <= 0:
        sys.exit("--joints must be within 1-8 and --speed must be positive")
    o, arm, grip = common.open_motors(args.interface, fd=not args.no_fd)

    # Measured angles (rad) of the 7 arm joints and the gripper
    def read():
        return np.array([m.get_position() for m in arm.get_motors()]
                        + [grip.get_motors()[0].get_position()])

    # Absolute measured torque (Nm) of each motor
    def torques():
        return np.array([abs(m.get_torque()) for m in arm.get_motors()]
                        + [abs(grip.get_motors()[0].get_torque())])

    # Command every motor to the target angles with the given stiffness
    def send(target, kp):
        arm.mit_control_all([oa.MITParam(kp[i], KD[i], float(target[i]), 0.0, 0.0)
                             for i in range(7)])
        grip.mit_control_all([oa.MITParam(kp[7], KD[7], float(target[7]), 0.0, 0.0)])
        o.recv_all()

    common.enable_without_torque(o, arm, grip)

    start = read()
    # Selected motors go to 0; the others keep their current angle
    selected = np.array([(i + 1) in moving for i in range(8)])
    target = np.where(selected, 0.0, start)
    # The move takes at least 2 s; commands go out every 10 ms
    seconds = max(2.0, float(np.rad2deg(np.abs(target - start).max())) / args.speed)
    print("Motor  now(deg)  move(deg)")
    for i in range(8):
        print(f"M{i + 1}   {np.rad2deg(start[i]):8.1f}  {np.rad2deg(target[i] - start[i]):8.1f}"
              + ("" if selected[i] else "  (held)"))
    print(f"Move time: {seconds:.1f} s", flush=True)
    if not o.is_bus_healthy():
        common.release(o, "Bus not healthy; nothing moved.")
        sys.exit(1)
    if args.dry_run:
        common.release(o, "Dry run; nothing moved.")
        return
    if not args.yes and input("Type 'go' to move: ").strip() != "go":
        common.release(o, "Cancelled; nothing moved.")
        sys.exit(1)

    # Choose each motor's gain, then hold the starting pose for 0.3 s and check the arm
    # stays there before moving
    kp = [KP[i] if selected[i] else HOLD_KP[i] for i in range(8)]
    for _ in range(30):
        send(start, kp)
        time.sleep(0.01)
    # Stop if any joint drifted more than 5 degrees while holding
    if np.max(np.abs(read() - start)) > np.deg2rad(5):
        common.release(o, "Arm is not holding its pose; nothing moved.")
        sys.exit(1)

    # Move in a straight line in joint space, checking torque and the bus every step
    steps = int(seconds / 0.01)
    for n in range(1, steps + 1):
        send(start + (target - start) * n / steps, kp)
        time.sleep(0.01)
        tau = torques()
        if np.any(tau > TORQUE_ABORT) or not o.is_bus_healthy():
            common.release(o, f"Torque {np.round(tau, 2).tolist()} Nm or bus fault; aborted.")
            sys.exit(1)
    # Keep commanding the target for 1 s so the arm settles
    for _ in range(100):
        send(target, kp)
        time.sleep(0.01)

    final = read()
    print("Final (deg): " + ", ".join(
        f"M{i + 1} {np.rad2deg(final[i]):.2f}" for i in range(8)), flush=True)
    common.release(o, "Done. Motors disabled.")


if __name__ == "__main__":
    main()
