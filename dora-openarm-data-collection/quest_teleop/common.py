"""Shared helpers for the scripts that drive the right arm directly over CAN.

The arm moves by sending one joint-angle command every 1/HZ seconds. Every command
and the measured angle that follows it are written to a CSV log.
Joint order everywhere is J1..J7 followed by the gripper (index 7).
"""

import csv
import json
import os
import pathlib
import select
import subprocess
import sys
import termios
import time

DIR = pathlib.Path(__file__).resolve().parent
REPO = DIR.parent

# Re-run this script with the project's Python and the CAN library on the library
# path, so it works when started from any shell.
lib = os.path.expanduser("~/.local/lib")
if sys.prefix != str(REPO / ".venv") or lib not in os.environ.get("LD_LIBRARY_PATH", ""):
    python = str(REPO / ".venv" / "bin" / "python")
    if not os.path.exists(python):
        sys.exit(f"{python} not found. Run 'uv sync --locked' in {REPO} first.")
    os.environ["LD_LIBRARY_PATH"] = ":".join(p for p in (lib, os.environ.get("LD_LIBRARY_PATH")) if p)
    os.execv(python, [python, *sys.argv])

import numpy as np
import openarm_can as oa
import openarm_driver

CONFIG = REPO / "configs" / "openarm_v1_right.yaml"  # driver profile for the v1 right arm
WAYPOINTS = DIR / "waypoints.json"  # waypoints saved by record_waypoints
RESULTS = DIR / "results"  # default folder for CSV logs
SIDE = "right_arm"
# Motor model, CAN send ID and CAN reply ID of joints 1-7. open_motors() adds the gripper
# (ID 8) separately: send ID 0x08, reply ID 0x18 (each reply ID is the send ID + 0x10).
MOTOR_TYPES = [
    oa.MotorType.DM8009, oa.MotorType.DM8009,
    oa.MotorType.DM4340, oa.MotorType.DM4340,
    oa.MotorType.DM4310, oa.MotorType.DM4310, oa.MotorType.DM4310,
]
SEND_IDS = [1, 2, 3, 4, 5, 6, 7]
RECV_IDS = [0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17]
HZ = 100  # commands per second
HOME = np.zeros(8)  # the zero pose: all joints and the gripper at 0
# Stop if a joint is this far (rad) behind its command
MAX_ERROR = np.deg2rad(25)
# Largest command/measured gap (rad) for replaying a waypoint's command
COMMAND_TOLERANCE = 0.3


# Raised when the arm must stop: a safety stop, a lagging joint or a silent motor
class Blocked(Exception):
    pass


# CSV log with one row per command: time, phase, 8 commanded and 8 measured angles
class Log:
    def __init__(self, name, directory=RESULTS):
        directory.mkdir(parents=True, exist_ok=True)
        self.path = directory / f"{name}_{time.strftime('%Y%m%d_%H%M%S')}.csv"
        self.file = self.path.open("w", newline="")
        self.writer = csv.writer(self.file)
        self.writer.writerow(["time", "phase",
                              *[f"command{i}" for i in range(1, 9)],
                              *[f"measured{i}" for i in range(1, 9)]])
        self.start = time.monotonic()

    # Add one row of commanded and measured angles in degrees
    def write(self, phase, command, measured):
        self.writer.writerow([f"{time.monotonic() - self.start:.4f}", phase,
                              *np.round(np.rad2deg(command), 3),
                              *np.round(np.rad2deg(measured), 3)])
        self.file.flush()


# Format 8 joint angles (rad) as one row of degrees
def degrees(position):
    return "  ".join(f"{v:7.1f}" for v in np.rad2deg(position))


# Read waypoints.json and return one 8-value target (rad) per waypoint
def load_waypoints(path):
    if not path.exists():
        sys.exit(f"{path} not found. Record two waypoints first with quest_teleop/record_waypoints.")
    targets = []
    for point in json.loads(path.read_text())["waypoints"]:
        target = np.array(point["qpos"], dtype=float)
        # Replaying the teleop command instead of the measured angle keeps the same
        # gravity sag, but only if the two were close when the point was recorded
        if point["command"] is not None:
            command = np.array(point["command"], dtype=float)
            if np.abs(command - target)[:7].max() <= COMMAND_TOLERANCE:
                target = command
        targets.append(target)
    return targets


# Create the driver for the right arm; refuses if the CAN link or another node is in the way
def open_arm(interface):
    if not os.path.isdir(f"/sys/class/net/{interface}"):
        sys.exit(f"{interface} not found")
    # Refuse to start while the teleop arm node is also using the CAN bus
    if subprocess.run(["pgrep", "-f", r"bin/dora-openarm( |$)"],
                      capture_output=True).returncode == 0:
        sys.exit("The teleop arm node is still running; stop teleop first.")
    return openarm_driver.SingleArmDriver(SIDE, openarm_driver.Config(CONFIG),
                                          can_interface=interface)


# Open the CAN link for set_zero.py and go_to_zero.py, which talk to the motors without the
# driver: register the 7 arm motors and the gripper, and read state replies.
# Returns the OpenArm object, the arm motors and the gripper.
def open_motors(interface, fd=True):
    if not os.path.isdir(f"/sys/class/net/{interface}"):
        sys.exit(f"{interface} not found")
    o = oa.OpenArm(interface, fd)
    o.init_arm_motors(MOTOR_TYPES, SEND_IDS, RECV_IDS)
    o.init_gripper_motor(oa.MotorType.DM4310, 0x08, 0x18)
    o.set_callback_mode_all(oa.CallbackMode.STATE)
    return o, o.get_arm(), o.get_gripper()


# Enable the motors, then send zero-gain commands (no torque) so each motor reports its
# position before anything is held
def enable_without_torque(o, arm, grip):
    o.enable_all()
    o.recv_all()
    for _ in range(10):
        arm.mit_control_all([oa.MITParam(0, 0, 0, 0, 0)] * 7)
        grip.mit_control_all([oa.MITParam(0, 0, 0, 0, 0)])
        o.recv_all()
        time.sleep(0.02)


# Print a message, then switch all motors off
def release(o, message):
    print(message, flush=True)
    o.disable_all()
    o.recv_all()


# Ask the operator to clear the workspace before the arm moves
def confirm(yes):
    print("The arm will first move to the zero pose.")
    if not yes and input("Clear the workspace, then type 'go': ").strip() != "go":
        sys.exit("Cancelled; nothing moved.")


# Discard keys typed before a prompt
def flush_input():
    if sys.stdin.isatty():
        termios.tcflush(sys.stdin, termios.TCIFLUSH)


# True if Enter was pressed since the last check (does not block)
def enter_pressed():
    if select.select([sys.stdin], [], [], 0)[0]:
        sys.stdin.readline()
        return True
    return False


# Send one command, check the arm is following, and log it
def step(arm, command, log, phase):
    # send_position returns False once the driver has triggered a safety stop
    if not arm.send_position(command):
        raise Blocked(f"safety stop: {arm.safety_stop_reason}")
    measured = arm.latest_state["qpos"]
    log.write(phase, arm.last_command, measured)
    # Compare the arm joints only; the gripper is allowed to lag when it closes on an object
    error = np.abs(measured - arm.last_command)[:7]
    if error.max() > MAX_ERROR:
        raise Blocked(f"J{error.argmax() + 1} is {np.rad2deg(error.max()):.0f} deg "
                      "behind its command")
    # get_health() lists each motor's status; SILENT means it stopped replying
    if "SILENT" in arm.get_health()[0]:
        raise Blocked("a motor stopped answering")
    time.sleep(1 / HZ)


# Move in a straight line in joint space to `target` at `speed` (rad/s of the farthest of
# J1-J7; a gripper-only move always takes the 1 s minimum). Returns False if `stop` ended
# the move early. `show` prints the angles twice a second.
def move(arm, target, speed, log, phase, stop=None, show=False):
    start = np.array(arm.last_command, dtype=float)
    # The farthest joint sets the duration (at least 1 s); every joint arrives together
    steps = int(max(1.0, np.abs(target - start)[:7].max() / speed) * HZ)
    for n in range(1, steps + 1):
        if stop is not None and stop():
            return False
        # Command the point n/steps of the way from start to target
        step(arm, start + (target - start) * n / steps, log, phase)
        if show and n % (HZ // 2) == 0:
            print(degrees(arm.latest_state["qpos"]), flush=True)
    return True


# Keep commanding the current position for `seconds`
def hold(arm, seconds, log, phase):
    command = np.array(arm.last_command, dtype=float)
    for _ in range(int(seconds * HZ)):
        step(arm, command, log, phase)


# Hold a position until Enter is pressed or the driver blocks commands
def park(arm, position, message):
    flush_input()
    print(message, flush=True)
    while not enter_pressed():
        if not arm.send_position(position):
            return
        time.sleep(1 / HZ)


# Hold still until the operator presses Enter, so they can clear the path or support the
# arm before it moves home or goes limp
def wait_for_operator(arm, position):
    if arm.safety_stop_reason is None:
        park(arm, position, "Holding. Clear the path, then press Enter to go home.")
    if arm.safety_stop_reason is not None:
        flush_input()
        print(f"Driver safety stop: {arm.safety_stop_reason}")
        input("SUPPORT THE ARM. Pressing Enter DISABLES the motors: ")


# Start the arm, run `body`, then let the driver return the arm to zero and disable it.
# After a driver safety stop the motors are only disabled, so the arm goes limp.
# On a fault or Ctrl-C the arm holds its pose until the operator presses Enter.
def session(arm, body):
    try:
        if not arm.start():
            raise Blocked("the arm did not start")
        body()
    except Blocked as problem:
        print(f"STOPPED: {problem}", flush=True)
        # The arm may not have a last command yet, so hold where it is measured
        wait_for_operator(arm, np.array(arm.fetch_position(), dtype=float))
        sys.exit(1)
    except KeyboardInterrupt:
        print("\nInterrupted.", flush=True)
        wait_for_operator(arm, np.array(arm.last_command, dtype=float))
    finally:
        arm.stop()
