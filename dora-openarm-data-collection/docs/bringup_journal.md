# Bring-up journal: OpenArm v1, right arm

Notes from getting our arm running in November and December 2026, kept for the next
team. The arm is an OpenArm v1 with one right arm on `can0`. Nothing is connected to
`can1`. The adapter is a PEAK PCAN-USB Pro FD, which Linux handles as SocketCAN.

## What we changed on the motors

These changes are stored in the motors, so they stay after a power cycle.

- **CAN speed.** The motors arrived set to 1 Mbit/s classic CAN. We changed all eight
  to 5 Mbit/s CAN FD with `openarm-can-cli change_baud --save`, which is what the
  docs recommend. Each motor's flash allows only about 10,000 writes, so do not put
  `--save` in a loop.
- **Motor IDs.** The unit came with motors 6 and 8 swapped: the gripper answered as
  ID 6 and the wrist joint as ID 8. The driver and the docs expect 1-7 to be J1-J7
  and 8 to be the gripper, so we swapped them back with `change_id`, using a spare
  ID so two motors never shared one. The config in this repo is correct only for
  the corrected order.
- **Zero position.** The stock calibration drives each joint into its stop. It
  worked for J5, J6, J7 and the gripper, but not for J4. The arm support blocks J4's
  elbow, so the stall we recorded was the support and not the joint stop. We
  never tried J1-J3 because their sweeps carry the whole arm. Instead we zeroed all
  eight joints in place with `quest_teleop/set_zero.py` on 2026-12-01, with the arm
  held in a pose we judged to be the model's zero. That pose is not exact, so expect
  errors of a few degrees on the large joints. They add up at the hand.

## Things that cost us time

- **Bus-off.** `openarm-can-cli show_param` always sends CAN FD frames. While the
  motors were still on classic CAN they never acknowledged, and `can0` went
  `BUS-OFF`. Always bring the interface up with `restart-ms 100` so it recovers.
  `quest_teleop/can` does this.
- **A silent bus is not a broken link.** The motors only transmit when they are polled
  or enabled. A classic-CAN parameter read gets an answer in either mode, so it is a
  safe first probe.
- **Some CLI commands call `sudo` themselves** (`can_configure`, `discover`). Run them
  in your own terminal.
- **`set_zero` in the CLI disables the motor first.** A joint under gravity falls
  before the zero is written. Our `set_zero.py` writes the zero while the motors are
  enabled and holding. Without `--id`, the CLI command zeroes all eight motors.
- **Joints move while the motors are off.** After a script ends, a wrist joint can sag
  or be moved by hand, so the next run does not start where the last one ended.
- **Soft gains stop short.** With stiffness 3-5, joints stopped 1-10 degrees short of
  their target. Raise stiffness gradually and keep a torque abort.
- **The first state reply after enabling is a placeholder.** Wait for a real reply
  before you record a starting position.

## Open items

- J4 was zeroed in place, not against its stop. Clear the arm support from the
  elbow's path, check the span with a free sweep, and redo J4, then J3, J2 and J1
  with someone at the arm.
- The motor models (`DM8009` for J1-J2, `DM4340` for J3-J4, `DM4310` for the rest)
  are inferred from firmware versions. A wrong model scales position, velocity and
  torque, so confirm them before you raise any limits.
- The direction convention (which way is positive on each joint) was not checked
  against the physical joints beyond the Quest hand-direction test.
- The second arm on `can1` was never connected or tested.
- On 2026-12-07 and 12-09, J5 reported `COIL_OVERHEAT`, twice followed by a safety stop
  that blocked all commands. On 12-09 J5 read 182 degrees at rest (its range is
  +/-90) before returning to about 0. We do not know the cause. If the arm will not
  move, check `out/<run>/log_right.jsonl` first.
