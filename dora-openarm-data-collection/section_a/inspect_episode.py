#!/usr/bin/env python3
"""A4: check a recorded pickup.

Finds the first close command and the moment the fingers stop, shows the camera frame and
the joint angles at each, and reports camera gaps, frozen frames and timing offsets. Images and a report are saved
in <dataset>/inspect_episode<N>/.
"""

import argparse
import pathlib
import sys

# Make quest_teleop/common.py importable
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent / "quest_teleop"))

import common
import cv2
import matplotlib

matplotlib.use("Agg")  # draw to files only, no window

import matplotlib.pyplot as plt
import numpy as np
import pyarrow.parquet as pq
import yaml

# Gripper angle (deg) halfway between released and fully pulled trigger: the midpoint of
# GRIPPER_OPEN_DEG (-55) and GRIPPER_CLOSED_DEG (0) in dataflow-v1-right.yaml
HALF = -27.5
# Margin (deg) above the most open command within which the gripper still counts as open
CLOSE_STEP = 5.0
# Time (s) a close must last, and time the fingers must stay still
SUSTAIN = 0.5
SETTLE = 0.3
# Command/measured gap (deg) that flags an arm not following (record_gate.py uses the same)
MAX_GAP = 15.0
# Recording problems that are reported as warnings
MAX_FRAME_GAP = 0.1  # s between camera frames
MAX_FROZEN = 3  # identical frames in a row
MAX_OFFSET = 0.05  # s between the close command and the nearest frame or state sample
JOINTS = [*[f"J{i}" for i in range(1, 8)], "gripper"]


# Read an arm state file: timestamps in seconds and joint angles in degrees (8 columns)
def load_state(path):
    table = pq.read_table(path)
    t = table["timestamp"].cast("int64").to_numpy() / 1e9
    qpos = np.rad2deg(np.array(table["qpos"].to_pylist()))
    return t, qpos


# Index of the time in `times` closest to t
def nearest(times, t):
    return int(np.abs(times - t).argmin())


# Mask of the samples from t[index] to `seconds` later
def window(t, index, seconds):
    return (t >= t[index]) & (t <= t[index] + seconds)


# Index where the first sustained close starts. A close counts when the gripper command
# rises through HALF and stays above it for SUSTAIN seconds; the start is then the sample
# right after the last one still within CLOSE_STEP of the lowest (most open) command before it.
def first_close(t, command):
    opened = np.flatnonzero(command < HALF)
    if not opened.size:
        return None
    for i in range(opened[0] + 1, len(command)):
        if command[i - 1] < HALF <= command[i] and t[-1] - t[i] >= SUSTAIN:
            if np.all(command[window(t, i, SUSTAIN)] >= HALF):
                low = command[:i].min()
                return int(np.flatnonzero(command[:i] <= low + CLOSE_STEP)[-1]) + 1
    return None


# Index where the fingers first stay still after closing: both the command and the
# measured angle change by under 1 deg for SETTLE seconds, meaning the fingers are
# stopped on the cube
def first_grasp(t, command, measured, close):
    for i in range(close, len(command)):
        if t[-1] - t[i] < SETTLE:
            break
        still = window(t, i, SETTLE)
        if command[i] >= HALF and np.ptp(command[still]) < 1 and np.ptp(measured[still]) < 1:
            return i
    return None


# Id of the last episode marked successful in the dataset's metadata.yaml
def last_success(dataset):
    episodes = yaml.safe_load((dataset / "metadata.yaml").read_text())["episodes"]
    saved = [e["id"] for e in episodes if e["success"]]
    if not saved:
        sys.exit("No successful episode in this dataset; pass --episode.")
    return saved[-1]


def newest_dataset():
    """Most recent recording with a successful episode; empty runs are skipped."""
    for dataset in sorted((common.REPO / "data").glob("pickup-*"), reverse=True):
        metadata = dataset / "metadata.yaml"
        if not metadata.exists():
            continue
        episodes = yaml.safe_load(metadata.read_text())["episodes"]
        if any(e["success"] for e in episodes):
            return dataset
    sys.exit("No recording with a successful episode in data/.")


# Longest run of consecutive frames with identical bytes (a frozen camera)
def longest_frozen(paths):
    longest = run = 1
    previous = paths[0].read_bytes()
    for path in paths[1:]:
        current = path.read_bytes()
        run = run + 1 if current == previous else 1
        longest = max(longest, run)
        previous = current
    return longest


# Load an image file as RGB for plotting
def read_rgb(path):
    return cv2.cvtColor(cv2.imread(str(path)), cv2.COLOR_BGR2RGB)


def main():
    parser = argparse.ArgumentParser(description="A4: check a recorded pickup")
    parser.add_argument("dataset", type=pathlib.Path, nargs="?",
                        help="dataset directory (default: newest with a successful episode)")
    parser.add_argument("--episode", help="default: last successful episode")
    args = parser.parse_args()
    dataset = args.dataset or newest_dataset()
    number = args.episode or last_success(dataset)
    episode = dataset / "episodes" / number

    # Commanded targets (action) and measured angles (obs) of the right arm, plus the frames
    action_t, action = load_state(episode / "action" / "arms" / "right" / "state.parquet")
    obs_t, obs = load_state(episode / "obs" / "arms" / "right" / "state.parquet")
    frames = sorted((episode / "cameras" / "ceiling").glob("*.jpeg"),
                    key=lambda p: int(p.stem))
    frame_t = np.array([int(p.stem) for p in frames]) / 1e9
    start = min(action_t[0], obs_t[0], frame_t[0])  # time zero for the report and plots
    gaps = np.diff(frame_t)  # time between consecutive frames

    # Measured angles resampled onto the command times
    measured = np.column_stack([np.interp(action_t, obs_t, obs[:, i]) for i in range(8)])
    # How far each arm joint was from its command (the gripper is excluded)
    gap = np.abs(action - measured)[:, :7]

    close = first_close(action_t, action[:, 7])
    if close is None:
        sys.exit("No sustained gripper close command in this episode.")
    grasp = first_grasp(action_t, action[:, 7], measured[:, 7], close)
    # Moments to show: when the close was commanded and when the fingers stopped
    events = {"close": ("first close command", close)}
    if grasp is not None:
        events["grasp"] = ("fingers stopped", grasp)

    frozen = longest_frozen(frames)
    report = [
        f"episode: {episode}",
        f"samples: {len(action_t)} commands, {len(obs_t)} states, {len(frames)} frames",
        f"camera rate: {1 / np.median(gaps):.1f} fps, largest gap {gaps.max() * 1000:.0f} ms",
        f"longest run of identical frames: {frozen}",
        # The joint number is the column with the largest gap
        f"largest command/measured gap: {gap.max():.1f} deg (J{gap.max(axis=0).argmax() + 1})",
    ]
    if gap.max() > MAX_GAP:
        report.append("WARNING: the arm was not following its commands; record again.")
    if grasp is None:
        report.append("WARNING: the fingers never stopped after closing.")
    if gaps.max() > MAX_FRAME_GAP:
        report.append(f"WARNING: the camera paused for {gaps.max() * 1000:.0f} ms; "
                      "check the camera and USB cable.")
    if frozen > MAX_FROZEN:
        report.append("WARNING: the image froze; the camera is repeating frames.")

    # For each moment: the nearest camera frame and a table of commanded vs measured angles
    tables = {}
    for key, (label, index) in events.items():
        t = action_t[index]
        frame, state = nearest(frame_t, t), nearest(obs_t, t)
        table = ["joint    commanded(deg)  measured(deg)",
                 *[f"{n:8s} {action[index, i]:14.1f}  {obs[state, i]:13.1f}"
                   for i, n in enumerate(JOINTS)]]
        if max(abs(frame_t[frame] - t), abs(obs_t[state] - t)) > MAX_OFFSET:
            report.append(f"WARNING: the camera or state sample nearest the {label} is more than "
                          f"{MAX_OFFSET * 1000:.0f} ms away; the timestamps do not line up.")
        tables[key] = (label, t, frame, table)
        report += ["",
                   f"{label}: t = {t - start:.3f} s",
                   f"frame offset: {(frame_t[frame] - t) * 1000:+.1f} ms, "
                   f"state offset: {(obs_t[state] - t) * 1000:+.1f} ms",
                   *table]

    output = dataset / f"inspect_episode{number}"
    output.mkdir(exist_ok=True)
    (output / "report.txt").write_text("\n".join(report) + "\n")
    print("\n".join(report))

    # Frame at each event beside its joint table
    for key, (label, t, frame, table) in tables.items():
        fig, (image, text) = plt.subplots(1, 2, figsize=(13, 5), width_ratios=[3, 2])
        image.imshow(read_rgb(frames[frame]))
        image.set_title(f"Color frame, {label} (t = {t - start:.3f} s)")
        image.axis("off")
        text.text(0, 0.5, "\n".join(table), family="monospace", va="center")
        text.axis("off")
        fig.tight_layout()
        fig.savefig(output / f"aligned_{key}.png", dpi=150)

    # Camera frames from 0.3 s before to 0.8 s after the close command
    t = action_t[close]
    offsets = [-0.3, 0.0, 0.2, 0.4, 0.8]
    fig, axes = plt.subplots(1, len(offsets), figsize=(18, 3.2))
    for axis, offset in zip(axes, offsets):
        axis.imshow(read_rgb(frames[nearest(frame_t, t + offset)]))
        axis.set_title(f"{offset:+.1f} s")
        axis.axis("off")
    fig.tight_layout()
    fig.savefig(output / "closing_frames.png", dpi=150)

    # Gripper command and measured angle over the whole episode, with the two moments marked
    fig, axis = plt.subplots(figsize=(10, 4))
    axis.plot(action_t - start, action[:, 7], label="commanded")
    axis.plot(obs_t - start, obs[:, 7], label="measured")
    for (label, t, _, _), style in zip(tables.values(), ["--", ":"]):
        axis.axvline(t - start, color="k", linestyle=style, label=label)
    axis.set_xlabel("time (s)")
    axis.set_ylabel("gripper (deg)")
    axis.legend()
    fig.tight_layout()
    fig.savefig(output / "gripper.png", dpi=150)
    print(f"saved {output}")


if __name__ == "__main__":
    main()
