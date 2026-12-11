# Section A: hardware test procedure

Run every command from the `dora-openarm-data-collection` folder.
Only one program can use `can0` at a time.
Setup is in `quest_teleop/README.md`. The firewall step in `a4` without an IP works only
with firewalld; with ufw or no firewall pass the headset IP: `section_a/a4 <headset IP>`.

**Safety:** safety glasses on, one person with a hand on the power switch, nothing
in the arm's reach. Every script that drives the arm (`a1` to `a4`, `run_waypoints`, the
teleop server) first moves it to the stored zero over 3 s.
For anything unexpected, cut power.

Film steps 4 to 7 with a phone, with the arm and the terminal both visible.

## Scope and limits

This covers only Section A of the ACT final project: connecting the arm, replaying a
motion, cycling the gripper and recording one pickup. Dataset conversion, training and
autonomous trials (Section B) were not done.

- **Right arm only.** The scripts use the right arm of an OpenArm v1 on `can0`. The right
  arm is fixed in `quest_teleop/common.py` (`SIDE`), the recorder inputs in `record_pickup`
  (`arm_right_*`) and the paths read by `inspect_episode.py` (`arms/right`). The left arm
  and a second CAN interface would need changes in all of these.
- **Hardware profile.** `configs/openarm_v1_right.yaml` describes this v1 unit, not the stock
  v2 pedestal profile.
- **Joint 5 can overheat.** If the arm will not move, read the newest `out/<run>/log_right.jsonl`
  for `COIL_OVERHEAT` or a safety stop. `docs/bringup_journal.md` records how the arm was
  set up and what is still open.

### Changes to upstream code

These submodules point at lippyRobotics forks; the changes are the commits on each
fork's `v1-right-section-a` branch.

- `nodes/dora-openarm`: `--align-gripper-threshold-deg` sets the right gripper angle in
  degrees above which the arm starts aligning (-30 here, so the trigger must be pulled
  about half-way with the -55 to 0 range).
- `nodes/dora-openarm-webxr`: gripper open and closed angles come from
  `GRIPPER_OPEN_DEG` and `GRIPPER_CLOSED_DEG`; the headset page prints status messages;
  the browser uses no STUN server, and `ICE_SERVERS: "[]"` in the dataflow does the same
  for the node, so the headset connects over the local network only.
- `lib/openarm_mujoco/v1/scene_teleop.xml` and `openarm_bimanual_teleop.xml`: the v1 arm
  model with the `right_ee_control_point` site the IK tracks and an `arm_origin` site.

## Quick commands

```bash
section_a/can                 # set up can0 and check the motors
section_a/a1                  # start, stop, reset
section_a/a2                  # three waypoint cycles and the J1 plot
section_a/a3                  # gripper cycles
section_a/a4                  # record a pickup, Ctrl-C, then it is checked
```

The detailed steps are below.

## 1. Connect

Power the arm, plug in the CAN adapter and the camera, then:

```bash
section_a/can
```

Pass: all 8 motors answer.

## 2. Set the zero (do this once, then never change it)

Support the arm and place it in the model zero pose: hanging straight, gripper
closed. Compare with the photo under "Zero Position Calibration" in the
[OpenArm motor configuration guide](https://docs.openarm.dev/setup/openarm-setup/motor-config/).

```bash
python3 quest_teleop/set_zero.py --dry-run
python3 quest_teleop/set_zero.py
python3 quest_teleop/go_to_zero.py --dry-run
```

Power cycle the arm and run the last command again.
Pass: all joints still read about 0. Open the fingers by hand and run
`python3 quest_teleop/go_to_zero.py --dry-run` again: motor 8 must read negative.

## 3. Check teleop and record the waypoints

Put the Quest and PC on the same network.

```bash
quest_teleop/record_waypoints --quest-ip <headset IP>
```

Open the printed address in the Quest browser and press Start. Hold the trigger
about half-way until the arm locks on to your hand.

Move slowly and check that forward, up and sideways match your hand, and that the
trigger closes the gripper. If any direction is wrong, stop and do not continue.

Press **A** at two points. Keep both clear of the table and pedestal, with the
first at least 20 deg from zero on some joint. Bring the arm back near its start,
then Ctrl-C.

```bash
quest_teleop/run_waypoints --dry-run
```

Pass: the angles look like the poses you chose.

## 4. A1: start, stop, reset (20 pts)

A1 and A2 replay `quest_teleop/waypoints.json`. It is not in the repository because the
poses belong to one arm and table; record your own in step 3 first. Without it they stop with a message.

```bash
section_a/a1
```

1. The profile and live joint readings print with the motors off. Move a joint
   by hand so the readings change.
2. Type `go`.
3. Press Enter while the arm is moving (the move takes several seconds).
4. Press Enter again to return to zero.

Pass: profile shown, readings change, the arm stops on Enter, and it returns to zero.

## 5. A2: repeat a motion (20 pts)

```bash
section_a/a2
```

Run `section_a/a2 --dry-run` first to print the route without moving. During the run,
Ctrl-C holds the arm where it is; Enter then sends it straight to zero.

Pass: three full cycles and a plot of commanded against measured.

## 6. A3: gripper (15 pts)

```bash
section_a/a3
```

Keep fingers out of the gripper.
Pass: three cycles, fingers moving the way the terminal says, and a table of open
(about -45 deg) and closed (about 0 deg) values. `a3` opens to -45 deg; teleop opens to
-55 deg (the joint stops at -60).

## 7. A4: record one pickup (15 pts)

1. Mount the camera above and beside the table. Install `realsense-viewer` and the udev
   rules: on Ubuntu from Intel's apt repository (`librealsense2-utils` and
   `librealsense2-udev-rules`, see the
   [Linux distribution guide](https://github.com/realsenseai/librealsense/blob/master/doc/distribution_linux.md));
   on other distributions use the `librealsense` package if there is one, or copy
   [99-realsense-libusb.rules](https://github.com/realsenseai/librealsense/blob/master/config/99-realsense-libusb.rules)
   to `/etc/udev/rules.d/` and run `sudo udevadm control --reload`. The Python package
   that records the frames is installed by `uv sync`. Replug the camera, then run
   `realsense-viewer` and check the cube and both fingertips stay visible through grasp
   and lift. Close the viewer. Without the udev rules `a4` fails with a USB permission error.
2. Start:

   ```bash
   section_a/a4 <headset IP>
   ```

3. Press **A** before aligning. Pass: the terminal says `A ignored`.
4. Align the arm, release the trigger so the gripper opens, press **A**.
5. Reach, squeeze the trigger on the cube, lift, hold 2 s.
6. Press **A** to save, or **B** to mark it failed and try again.
7. Bring the arm back near its start, then Ctrl-C.
8. Check the episode:

   ```bash
   python3 section_a/inspect_episode.py   # a4 runs this for you
   ```

Pass:
- no `WARNING` lines. The inspector warns about a camera pause over 100 ms, more than 3
  identical frames in a row, and a frame or state sample more than 50 ms from the close
  command or the moment the fingers stop. The limits are constants at the top of `inspect_episode.py`.
- in `closing_frames.png` the fingers start closing at about +0.0 s
- `aligned_grasp.png` shows the fingers on the cube

## Files to keep

`data/` is git-ignored, so copy it somewhere safe; it is not pushed with the repository.

- `section_a/results/`: A1 to A3 logs, plot and gripper table
- `data/pickup-*/`: the episode and its `inspect_episode*/` images
