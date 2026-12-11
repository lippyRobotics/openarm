# Quest teleop for the OpenArm v1 right arm

| Script | Purpose |
|---|---|
| `can` | Bring up `can0` and check that all 8 motors answer |
| `set_zero.py` | Write the current pose of all 8 motors as their zero |
| `go_to_zero.py` | Move the arm to its stored zero |
| `start_server.sh` | Bring up CAN, open the firewall, and run the server the Quest connects to |
| `record_waypoints` | Teleop with two waypoints recorded on the A button |
| `run_waypoints` | Replay the waypoints for several cycles and log commanded and measured angles |
| `plot_joint.py` | Plot commanded against measured angle for one joint from a log |
| `common.py` | Shared helpers used by the scripts above |

Motor IDs 1-7 are joints J1-J7 and ID 8 is the gripper. The motors are set to
CAN FD at 5 Mbit/s.

## Setup

These scripts need a Linux PC with SocketCAN, `sudo`, `uv`, and a CAN adapter that appears
as `can0`. They were developed on Arch Linux. The scripts call only standard Linux tools
(`ip`, `ss`, `pgrep`, `systemctl`, `openssl`), and only the package names in step 1 differ
between distributions. The firewall step in `start_server.sh` handles firewalld and ufw;
with any other firewall, open TCP 8443 and allow all traffic from the headset's IP yourself
(the video and controller data use other ports). ufw rules added by the script stay after
it ends; firewalld rules last until firewalld reloads.

The project is the `dora-openarm-data-collection` folder of the team repository. Clone
it with the submodules, and run every command from that folder:

```bash
git clone --recurse-submodules https://github.com/lippyRobotics/openarm.git
cd openarm/dora-openarm-data-collection
# or, in an existing clone: git submodule update --init --recursive
```

1. Install the system packages:

   ```bash
   # Ubuntu / Debian
   sudo apt update
   sudo apt install -y build-essential cmake pkg-config libcli11-dev git curl openssl iproute2 procps
   # Fedora
   sudo dnf install -y gcc-c++ make cmake pkgconf-pkg-config cli11-devel git curl openssl iproute procps-ng
   # Arch
   sudo pacman -S --needed base-devel cmake cli11 git curl openssl iproute2 procps-ng
   ```

2. Install uv:

   ```bash
   curl -LsSf https://astral.sh/uv/install.sh | sh
   export PATH="$HOME/.local/bin:$PATH"
   ```

3. Build and install the CAN library into `~/.local`:

   ```bash
   cmake -S lib/openarm_can -B /tmp/openarm_can_build -DCMAKE_BUILD_TYPE=Release \
     -DCMAKE_INSTALL_PREFIX="$HOME/.local" -DCMAKE_INSTALL_LIBDIR=lib
   cmake --build /tmp/openarm_can_build -j"$(nproc)"
   cmake --install /tmp/openarm_can_build
   ```

4. Install the Python environment (uv downloads Python 3.12). The `openarm-can` Python
   package is built here against the library from step 3, so step 3 must come first:

   ```bash
   CMAKE_PREFIX_PATH="$HOME/.local" uv sync --locked
   ```

5. Create the TLS certificate the headset browser requires:

   ```bash
   ./nodes/dora-openarm-webxr/example/prepare_tls.sh "$(uname -n).local"
   ```

   The certificate lasts 365 days; run the command again when it expires. On Fedora the
   script's `/etc/ssl/openssl.cnf` may not exist; if it fails, run
   `sudo ln -s /etc/pki/tls/openssl.cnf /etc/ssl/openssl.cnf` first.

6. Plug in the PCAN-USB Pro FD adapter and power the arm. Check that the
   interface exists:

   ```bash
   ip -br link | grep can
   ```

   The adapter is handled by the kernel driver, so `can0` should appear. The adapter has
   two channels; plug the arm into the one that appears as `can0`.

7. Put the PC and the Quest on the same Wi-Fi network. The network must allow
   devices to reach each other (no client isolation); a phone hotspot works.
   The headset's IP is in its Wi-Fi settings (select the connected network).

8. Check the setup before moving the arm:

   ```bash
   export LD_LIBRARY_PATH="$HOME/.local/lib"
   .venv/bin/python -c "import openarm_can, dora; print('ok')"
   quest_teleop/can
   python3 quest_teleop/go_to_zero.py --dry-run
   ```

   `quest_teleop/can` sets up `can0` (it asks for the sudo password) and lists the motors;
   all 8 should answer. `go_to_zero.py --dry-run` enables the motors without torque, prints
   their angles, and disables them; nothing moves.

## Usage

Only one program can use the CAN bus at a time. Stop the server before running
the zeroing scripts.

The Python scripts start themselves in the project environment (`.venv`), so
`python3 quest_teleop/<script>.py` works from any shell. Run them from the `dora-openarm-data-collection` folder.

Set the current pose as zero (the arm must be in the pose you want as zero):

```bash
python3 quest_teleop/set_zero.py --dry-run
python3 quest_teleop/set_zero.py
```

Move to the stored zero:

```bash
python3 quest_teleop/go_to_zero.py --dry-run
python3 quest_teleop/go_to_zero.py
```

Options for `go_to_zero.py`: `--joints 2,5,7,8` moves only those motors (default: all 8),
`--speed 8` sets the speed of the farthest joint in deg/s (default 15), `-y` skips the prompt.
Both scripts take `-i` for another CAN interface and `--no-fd` for classic CAN. The teleop
dataflow itself is fixed to `can0` (`dataflow-v1-right.yaml`, `configs/openarm_v1_right.yaml`).

Start the server (`--quest-ip` lets the headset through the firewall; leave it out if the
PC has no firewall):

```bash
quest_teleop/start_server.sh --quest-ip <headset IP>
```

Then on the Quest:

1. Open the Meta Quest Browser and go to the `https://<PC IP>:8443/` address the script prints.
2. Choose Advanced, then Proceed, at the certificate warning.
3. Wait for the spinner to clear, press Start, and allow the immersive session. Passthrough must be on.
4. Face the way the arm points, with the right controller held at a relaxed neutral pose.
5. Hold the right trigger about half-way or more to align the arm to your hand. After it locks on, the trigger controls the gripper.

Ctrl-C in the server terminal stops it. The arm returns to zero and the motors disable.

## Waypoints

Record two waypoints during teleop, then replay them.

1. Record (use this instead of `start_server.sh`; it takes the same options):

   ```bash
   quest_teleop/record_waypoints
   ```

   Teleoperate as usual. Press **A** on the right controller at each of the two
   points, with the arm aligned and holding still. **B** discards and starts over.
   The terminal reports each recording; nothing shows in the headset.
   `quest_teleop/waypoints.json` is written after the second point.

2. Stop teleop with Ctrl-C, then replay:

   ```bash
   quest_teleop/run_waypoints --dry-run   # print the angles, nothing moves
   quest_teleop/run_waypoints             # waypoint 1, 2, home, three times
   ```

   Home is the zero pose. Each move is a straight line in joint space, **not** the
   path you drove, so check that waypoint 1 -> 2 -> home is clear (including the
   arm support near the elbow) and keep a hand on the power switch. It stops if a
   joint falls 25 deg behind its command. Ctrl-C holds the arm where it is; press Enter
   and it drives home and disables.
   Options: `--speed` (deg/s, default 20, max 45), `--dwell`, `--repeat`, `--file`.

Each waypoint stores the measured motor angles (`qpos`, radians, J1-J7 and
gripper) and the teleop target at that moment (`command`). Playback uses the
target when it is close to the measured angles, so the gravity sag matches.

## Configuration

| File | Contents |
|---|---|
| `dataflow-v1-right.yaml` | Nodes, gripper open/closed angles, IK model |
| `configs/openarm_v1_right.yaml` | Joint limits, speed limits, gains, start and stop poses |
| `configs/ik_v1_right.yaml` | IK joint speed caps, kept below the limits above |
| `view-webxr-v1-right.yaml` | Controller-to-arm position offset |

## Troubleshooting

| Symptom | Fix |
|---|---|
| `libopenarm_can.so.1: cannot open shared object file` | `export LD_LIBRARY_PATH="$HOME/.local/lib"` |
| Quest page does not load | Open TCP 8443 in the firewall; check client isolation with a phone on the same Wi-Fi |
| Page shows "the connection to the node was lost" | Check the headset's current IP in its Wi-Fi settings and pass it with `--quest-ip` |
| Start does nothing | Read the lines under the button; passthrough must be on for `immersive-ar` |
| `can0` shows BUS-OFF | Run `quest_teleop/can` again |
