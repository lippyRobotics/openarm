"""Dora node: record two arm waypoints during teleop.

A (right controller) records the next waypoint, B discards and starts over.
Started by `record_waypoints`; not meant to be run by hand.
"""

import json
import os
import pathlib
import time

import dora
import numpy as np
import pyarrow as pa

COUNT = 2  # waypoints to record


def values(value):
    """Joint values from a flat array or a [{"qpos" | "new_position": [...]}]."""
    if pa.types.is_struct(value.type):
        key = "qpos" if "qpos" in value.type.names else "new_position"
        value = value.field(key)[0].values
    return [float(x) for x in np.array(value, dtype=np.float32)]


# Print a status line and ring the terminal bell
def say(message):
    print(f"[waypoints] {message}\a", flush=True)


def main():
    path = pathlib.Path(os.environ["WAYPOINTS_FILE"])
    node = dora.Node()
    # points: waypoints so far; command: latest IK target; aligned: arm is following the hand;
    # pending: A was pressed and we are waiting for the arm's measured position
    points, command, aligned, pending = [], None, False, None
    was = {"button_a": False, "button_b": False}  # previous button states, to catch presses
    say(f"A = record waypoint 1 of {COUNT}, B = start over")
    for event in node:
        if event["type"] != "INPUT":
            continue
        name = event["id"]
        if name == "command":
            command = values(event["value"])
        elif name == "status":
            aligned = event["value"][0].as_py() == "aligned"
        elif name in was:
            pressed = bool(event["value"][0].as_py())
            # Act only on the moment a button goes down, not while it is held
            rising, was[name] = pressed and not was[name], pressed
            if not rising:
                continue
            if name == "button_b":
                points, pending = [], None
                say("discarded; press A to record waypoint 1")
            elif len(points) >= COUNT:
                say("both waypoints already saved; press B to record new ones")
            else:
                # Keep the command only if the arm is aligned.
                pending = {"command": command if aligned else None}
                node.send_output("request_position", pa.array([True]))
        elif name == "position" and pending is not None:
            point = {"qpos": values(event["value"]), **pending}
            pending = None
            points.append(point)
            degrees = np.round(np.rad2deg(point["qpos"]), 1).tolist()
            say(f"waypoint {len(points)} recorded (deg): {degrees}")
            if len(points) == COUNT:
                data = {"recorded": time.strftime("%F %T"), "waypoints": points}
                # Write to a temporary file first so a crash cannot leave a half-written file
                temp = path.with_suffix(".tmp")
                temp.write_text(json.dumps(data, indent=2) + "\n")
                temp.replace(path)
                say(f"saved {path}")


if __name__ == "__main__":
    main()
