"""Dora node: let the Quest A and B buttons through to the recorder UI only when allowed.

A starts an episode only after the arm is aligned with the hand and its measured angles
match the commanded ones. While an episode is recording, A saves it and B marks it failed.
"""

import dora
import numpy as np
import pyarrow as pa

# Largest command/measured joint gap (rad) for starting an episode
MAX_GAP = np.deg2rad(15)


# Joint angles (rad) from a state message
def qpos(value):
    return np.array(value.field("qpos")[0].values, dtype=float)


def main():
    node = dora.Node()
    status = command = measured = None  # latest IK status, commanded and measured angles
    collecting = False  # True while an episode is recording
    pressed = {"button_a": False, "button_b": False}
    allowed = dict(pressed)  # whether the press in progress is passed on

    # True when the arm is following the hand and has no large command/measured gap
    def ready():
        if status != "aligned" or command is None or measured is None:
            return False
        return np.abs(command - measured)[:7].max() <= MAX_GAP

    for event in node:
        if event["type"] != "INPUT":
            continue
        name = event["id"]
        if name == "status":
            status = event["value"][0].as_py()
        elif name == "command":
            command = qpos(event["value"])
        elif name == "state":
            measured = qpos(event["value"])
        elif name == "episode":
            collecting = event["value"][0].as_py() == "start"
        else:
            down = bool(event["value"][0].as_py())
            # Decide once per press whether it reaches the UI
            if down and not pressed[name]:
                allowed[name] = collecting or (name == "button_a" and ready())
                if not allowed[name]:
                    print("A ignored: the arm is not aligned or not yet following its command" if name == "button_a"
                          else "B ignored: no episode is recording", flush=True)
            pressed[name] = down
            node.send_output(name, pa.array([down and allowed[name]]))


if __name__ == "__main__":
    main()
