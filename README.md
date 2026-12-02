# ws_mini — Robotis MINI camera motion imitation

Catkin workspace for the ECE 598 final project. A person stands in front of a camera and a ROBOTIS MINI imitates their arms and legs in real time (left maps to left, right to right), in MuJoCo simulation and on the real robot.

| Mode | Launch file | What drives the joints |
|---|---|---|
| MuJoCo simulation | `mujoco_imitation.launch` | the simulator |
| Wired real robot | `real_imitation.launch` | the PC (U2D2 plugged into the PC) |
| Wireless real robot | `remote_imitation.launch` | the robot's Orange Pi (U2D2 plugged into the Orange Pi) |

```
camera -> MediaPipe pose -> retargeting (16 joints) -> leg stabilizer -> center-of-mass safety filter
       -> /robotis_mini/whole_body_controller/command
            ├─ MuJoCo simulator
            ├─ wired bridge    (U2D2 -> 16 x XL-320)
            └─ wireless bridge (Wi-Fi/UDP -> Orange Pi -> U2D2 -> 16 x XL-320)
```

**Contents:** [Layout](#layout) · [1 Hardware](#1-hardware) · [2 Installation](#2-installation) · [3 Camera sources](#3-camera-sources) · [4 Simulation](#4-run-the-simulation-start-here) · [5 Calibration](#5-first-time-calibration-of-the-real-robot) · [6 Safety](#6-safety-rules) · [7 Wired robot](#7-wired-real-robot) · [8 Wireless robot](#8-wireless-real-robot) · [9 Parameters](#9-parameters) · [10 How it works](#10-how-it-works) · [11 Protection](#11-protection) · [12 Tools](#12-tools) · [13 Troubleshooting](#13-troubleshooting) · [14 Known limitations](#14-known-limitations) · [15 Changelog](#15-changelog) · [Copyright](#copyright)

## Control panel (no terminal)

After installation, run `./control_panel/install_shortcut.sh` once, then double-click **MINI Control Panel**. Use the browser page to start the simulation or the robot, stream the Windows camera, record, start the wireless receiver and run the servo tools. Its Stop button lowers the real robot into a crouch before torque goes off. See [`control_panel/README.md`](control_panel/README.md).

## Layout

| Path | Contents |
|---|---|
| `src/final_project/` | Final project ROS package: imitation node, retargeting, safety filter, wired / wireless robot bridges, launch files, tools, report sources (`docs/`) |
| `vision/` | Standalone MediaPipe skeleton script (`human_pose.py`), Windows camera streamer (`win_camera_sender.py`), pose model |
| `control_panel/` | Browser control panel: start, stop and record runs without a terminal |
| `src/MINI_Upgrade_Kit/` | Copy of [uiuckimlab/MINI_Upgrade_Kit](https://github.com/uiuckimlab/MINI_Upgrade_Kit) (branch `assn2`) with assignment-2 changes and an extended shoulder range in the MuJoCo model; provides the robot model and the MuJoCo / Gazebo simulators |

## 1. Hardware

- The simulation needs no robot hardware, only a camera or a video file.
- The real robot must first be upgraded with **KIMLAB's ROBOTIS MINI Upgrade Kit** (Orange Pi Lite 2, U2D2, BNO055 IMU, USB camera, power distribution board).
  - Assembly video: **[Assembly Instruction for KIMLAB's ROBOTIS MINI Upgrade Kit](https://youtu.be/Su98xT55EOg)**
  - Manual: `src/MINI_Upgrade_Kit/KIMLAB_MINI_Upgrade_Kit_manual.pdf`
- Servos: 16 x XL-320, Protocol 2.0, 1 Mbps, IDs 1–16 (odd = right, even = left).
- Power: two lithium cells, or a 7.5 V adapter (2.5 x 5.5 mm, at least 2 A). The adapter is recommended for long sessions.

| Joint | Right | Left | | Joint | Right | Left |
|---|---|---|---|---|---|---|
| Shoulder | 1 | 2 | | Thigh | 9 | 10 |
| Upper arm (biceps) | 3 | 4 | | Knee | 11 | 12 |
| Elbow | 5 | 6 | | Ankle | 13 | 14 |
| Hip roll | 7 | 8 | | Foot roll | 15 | 16 |

## 2. Installation

Ubuntu 20.04 (native or WSL2), ROS Noetic, Python 3.8. The commands below assume the workspace is `~/ws_mini`.

```bash
# 1. ROS and system packages
sudo apt install ros-noetic-desktop-full ros-noetic-dynamixel-sdk \
    ros-noetic-ros-control ros-noetic-ros-controllers python3-pip python3-venv
# 2. Clone and build
cd ~
git clone https://github.com/henrylee-dot/XiangLi_598.git ws_mini && cd ws_mini
source /opt/ros/noetic/setup.bash && catkin_make
mkdir -p recordings        # not in the repository; without it wireless runs save no CSV log
# 3. MuJoCo simulator environment
cd src/MINI_Upgrade_Kit/mini_ros_simulation/robotis_mini_mujoco
python3 -m venv .venv && .venv/bin/pip install -U "pip<25" && .venv/bin/pip install -r requirements.txt
cd -
# 4. Pose estimation (system Python)
pip3 install --user --no-deps mediapipe==0.10.11
pip3 install --user absl-py attrs "flatbuffers>=2.0" "protobuf>=3.11,<4" opencv-contrib-python==4.10.0.84 sounddevice
# 5. Device permissions; log out and in afterwards (WSL: run `wsl --shutdown` on Windows)
sudo usermod -aG video,dialout $USER
```

- mediapipe 0.10.11 is the last release for Python 3.8. It must be installed with `--no-deps`: its jaxlib dependency has no Python 3.8 build.
- If scipy is missing: `sudo apt install python3-scipy`.
- In every new terminal, first run `cd ~/ws_mini && source devel/setup.bash`.

**WSL2 only: USB devices** (laptop camera, U2D2) are passed in with [usbipd-win](https://github.com/dorssel/usbipd-win), from Windows PowerShell:

```powershell
usbipd list                              # find the BUSID
usbipd bind --busid <BUSID> --force      # as administrator, once
usbipd attach --wsl --busid <BUSID>      # after every reboot or re-plug
```

The camera appears as `/dev/video0` and the U2D2 as `/dev/ttyUSB0`. Native Ubuntu does not need this step.

## 3. Camera sources

Set with `camera_source:=<value>`:

| Value | Meaning |
|---|---|
| `0`, `1`, … | `/dev/videoN` camera |
| `win` | Captured on Windows and pushed to WSL over TCP 5600; image rotated 180° by default in the simulation and wired launch files |
| `http://…`, `rtsp://…` | Phone / network camera (e.g. DroidCam); reconnects automatically |
| path to a video file | Played once at its own speed; Windows files are under `/mnt/c/...` |

- **`win`**: for USB cameras that cannot go through usbipd (uncompressed YUYV only). Install `opencv-python` in Windows Python; the camera must not be bound to usbipd. Start the launch file first, then in a second terminal:
  ```bash
  cd ~/ws_mini
  python.exe "$(wslpath -w vision/win_camera_sender.py)" 0 $(hostname -I | cut -d' ' -f1)
  ```
  Pass the WSL IP, not 127.0.0.1 (which sometimes connects without delivering any image).
- **Phone**: held upright it usually needs `rotate:=90` or `rotate:=270`. Campus Wi-Fi may isolate devices; connect the PC to the phone's hotspot or use a home router.
- **Video**: the first frame must show a standing person, full body. It is held until the robot stands, follows that pose and has settled for 2 s; then the video plays. Afterwards the robot holds its last pose.

## 4. Run the simulation (start here)

```bash
# Laptop camera
roslaunch final_project mujoco_imitation.launch camera_source:=0
# Phone camera
roslaunch final_project mujoco_imitation.launch camera_source:=http://<phone-ip>:4747/video rotate:=90
# Video file
roslaunch final_project mujoco_imitation.launch camera_source:=/mnt/c/path/to/video.mp4
```

1. Stand upright with the whole body (shoulders, hips, knees, ankles) in view, thighs within 30° of the torso axis.
2. After 25 good frames in a row the robot blends into your pose over another 25 frames (about 2–4 s in total).
3. Imitation starts. If the legs leave the view, both legs hold their pose.
4. `q` in the camera window quits the imitation node; Backspace in the MuJoCo window resets the robot; Ctrl+C in the terminal stops everything.

| Text in the camera window | Meaning |
|---|---|
| `no person` | Nobody detected |
| `stand with full body in view n/25` | Waiting for a full standing body |
| `starting n/25` | Blending in |
| `tracking` | Imitating |
| `(legs not in view, holding)` | Legs not fully visible, legs hold |
| `(video paused)` | Video held at its first frame |
| `[support: double/l/r]` | Both feet / left foot / right foot carry the weight |

## 5. First-time calibration of the real robot

Suspend the robot, plug the U2D2 into the PC (attach it to WSL), power the robot, and stop any other program using the serial port.

```bash
source /opt/ros/noetic/setup.bash
cd ~/ws_mini/src/final_project/tools
python3 dxl_scan.py                  # read-only; should find 16 servos
python3 dxl_joint_test.py 1:10       # turns ID 1 by +10 deg and back
python3 dxl_pose_test.py zero        # all joints to 0 deg: arms horizontal, legs straight, soles flat
```

Record the result in `src/final_project/config/real_robot_calibration.yaml`: ticks = center + sign x angle (rad) x 195.3786. On our robot IDs 1 and 2 have `sign: -1`, all others `1`, and every center is 512. **Recalibrate for any other robot.**

## 6. Safety rules

1. Suspend or hold the robot on first runs, with someone ready to unplug the power.
2. **A normal exit turns all torque off and the robot collapses. Hold it before pressing Ctrl+C.**
3. `q` only stops the imitation node. Torque stays on until you press Ctrl+C.
4. If the log says `UNPLUG THE POWER`, unplug it immediately.
5. Only the arms are imitated by default on the real robot. Add `imitate_legs:=true` once they work.
6. The wired mode has no servo overload check: watch the robot closely during squats.

## 7. Wired real robot

```bash
# Optional: lower the U2D2 latency
echo 1 | sudo tee /sys/bus/usb-serial/devices/ttyUSB0/latency_timer
# Arms only first, then the whole body
roslaunch final_project real_imitation.launch camera_source:=0
roslaunch final_project real_imitation.launch camera_source:=0 imitate_legs:=true
```

Start-up: read all 16 servos → goals set to the present position → torque on → torso leveled (1.2 s) → stand up (about 3 s) → `ready, following`. Any starting pose is accepted. If the knees cannot lift the robot, the bridge turns torque off and exits.

## 8. Wireless real robot

### 8.1 Robot side (deploy once; copy again after code changes)

Plug the U2D2 back into the Orange Pi. It needs Python 3.6+, numpy, PyYAML and dynamixel_sdk, but no ROS. Put these files in one folder (e.g. `~/robot_wireless`):

- from `src/final_project/src/`: `robot_receiver.py`, `leg_governor.py`, `motion_smoother.py`, `stand_up.py`, `mini_joints.py`, `imu_reader.py`, `imu_stabilizer.py`
- from `src/final_project/config/`: `real_robot_calibration.yaml`
- optional, from `src/final_project/tools/`: `dxl_scan.py`, `servo_errors.py`, `record_pose.py` (they also run on the Orange Pi)
- if `import serial` fails and the robot has no internet access: copy the `serial` folder from the PC (`/usr/lib/python3/dist-packages/serial`) into the same folder

Copy the robot-side files again whenever any of them changes.  From the Ubuntu workspace:

```bash
cd ~/XiangLi_598
scp src/final_project/src/{robot_receiver.py,leg_governor.py,motion_smoother.py,stand_up.py,mini_joints.py,imu_reader.py,imu_stabilizer.py} \
    mini@<robot-ip>:~/robot_wireless/
scp src/final_project/config/real_robot_calibration.yaml \
    src/final_project/tools/{servo_errors.py,imu_test.py} \
    mini@<robot-ip>:~/robot_wireless/
```

If the virtual machine cannot reach the Windows hotspot, copy from Windows instead
(adjust the distribution name and paths):

```powershell
cd \\wsl$\Ubuntu-20.04\home\<wsl-user>\ws_mini\src\final_project
scp src/robot_receiver.py src/leg_governor.py src/motion_smoother.py src/stand_up.py src/mini_joints.py src/imu_reader.py src/imu_stabilizer.py config/real_robot_calibration.yaml <user>@<robot-ip>:~/robot_wireless/
scp tools/dxl_scan.py tools/servo_errors.py tools/record_pose.py <user>@<robot-ip>:~/robot_wireless/
```

### 8.2 Start order

1. Connect the Ubuntu PC, phone and Orange Pi to the same Wi-Fi/hotspot. Confirm that the
   phone and robot have addresses in the same subnet (tested example: phone
   `192.168.137.124`, robot `192.168.137.138`). Check `ping <robot-ip>` before enabling torque.
2. On the Orange Pi, find the U2D2 name with `ls -l /dev/ttyUSB*` and make the `port:` in
   `~/robot_wireless/real_robot_calibration.yaml` match it. Check the servos with
   `python3 servo_errors.py --port /dev/ttyUSB0` (change the port if needed). All 16 should
   answer with `error 0`.
3. Put the robot near its standing pose before startup (both feet flat, torso upright, knees
   bent about 30--45 degrees), hold it, then run on the Orange Pi:
   ```bash
   cd ~/robot_wireless
   python3 robot_receiver.py --imu
   ```
   Wait for `waiting for the PC`; torque is still off. `--imu` starts raw BNO055 telemetry
   without writing calibration/offset registers and without defining the current pose as zero.
4. With the robot still supported, run on Ubuntu. For a phone MJPEG camera:
   ```bash
   cd ~/XiangLi_598
   source devel/setup.bash
   roslaunch final_project remote_imitation.launch \
       robot_ip:=<robot-ip> transport:=direct \
       camera_source:="http://<phone-ip>:4747/video" imitate_legs:=true \
       log_file:="$HOME/XiangLi_598/recordings/frames_test.npz"
   ```
5. The status goes `checking` → `starting` → `following`; the robot follows you from then on.
   Test shallow, slow motions first and keep a hand ready to catch it.

- The default `transport:=windows` forwards UDP through Windows `python.exe`, so Python must be installed on Windows. On native Ubuntu use `transport:=direct`.
- The UDP port (`5700`) and key (`mini`) must match on both sides. Traffic is not encrypted: use your own hotspot or a trusted network.
- A phone camera should use its local Wi-Fi address, not a VPN/cellular address.  Use 640x480
  at 15--20 fps if 720p is delayed.  Large or repeated `no reply from the robot` gaps must be
  fixed before testing leg motion.
- With `camera_source:=win`, also pass `rotate:=180` if the image is upside down (this launch file defaults to 0).

### 8.3 Robot status

| Status | Meaning / what to do |
|---|---|
| `waiting` | Waiting for the PC |
| `checking` / `starting` / `following` | Self-check / standing up / following |
| `refused: …` | Self-check failed, torque never turned on; fix the cause and restart the PC program |
| `stalled` | Knees cannot lift the robot; it holds still with torque on. Hold it and stop the PC program |
| `fault: …` | Protection triggered, torque-off sent, receiver exits; fix the cause and restart it |

### 8.4 Lost connection and stopping

- No data for 0.5 s: the robot holds its pose, **torque stays on**; it resumes when the PC is back.
- PC program crashed: a new one can take over after 2 s, or hold the robot and press Ctrl+C on the robot side to turn torque off.
- Ctrl+C on the PC: torque off, the receiver goes back to waiting.
- Ctrl+C on the robot, or closing the SSH window: torque off and exit.
- Wireless runs are logged by default to
  `~/XiangLi_598/recordings/robot_<date>_<time>.csv` (position, load, voltage, temperature,
  goals and IMU telemetry). `log_file:=...npz` separately records camera/pose timing.

## 9. Parameters

**Launch arguments** (`name:=value`)

| Argument | Simulation | Wired | Wireless | Purpose |
|---|---|---|---|---|
| `camera_source` | 0 | win | 0 | Image source |
| `rotate` | 0 (180 for win) | 0 (180 for win) | 0 | Clockwise rotation 0/90/180/270 |
| `imitate_legs` | true | false | false | Imitate the legs |
| `balance_filter` | true | true | true | Center-of-mass safety filter |
| `leg_stabilize` | true | true | true | Leg jitter removal |
| `log_file` | empty | empty | empty | Save per-frame data to this .npz |
| `torso_lean` | – | 0 | 0 | Constant forward torso pitch (deg) |
| `squat_lean` | – | 4 | 4 | Extra forward pitch going down (deg at full depth) |
| `max_knee` | – | 2.25 | 2.25 | Maximum knee bend (rad, about 129°) |
| `rise_path` | fixed off | fixed on | fixed on | Hand-posed path while standing up; set in the launch files, not an argument |
| `start_pose` | – | stand | stand | `stand` = upright, `default` = crouched |
| `startup_time` | – | 3.0 | robot side | Stand-up time (s) |
| `max_rise_speed` | – | 0.6 | robot side | Knee speed limit while rising (rad/s) |
| `max_joint_speed` | – | 2.0 | robot side | Joint speed limit (rad/s) |
| `leg_sync` | – | true | always on | Thighs and ankles follow the measured knees |
| `robot_ip` | – | – | required | Robot address |
| `robot_port`, `key` | – | – | 5700, mini | Must match the robot |
| `transport` | – | – | windows | `windows` or `direct` |
| `robot_log_dir` | – | – | `~/XiangLi_598/recordings` | Wireless servo/IMU CSV directory |

"–" means the launch file has no such argument; the simulation limits the knees to 90° and starts crouched. In wireless mode `max_knee` and `start_pose` must match the robot side.

**`robot_receiver.py` options**: `--port 5700`, `--key mini`, `--calibration <file>`, `--start-pose stand`, `--startup-time 3`, `--min-knee 30` (deg), `--max-knee 2.25`, `--max-speed 2.0`, `--max-rise-speed 0.6`, `--smooth-omega 25` (0 = off), `--min-voltage 6.3`, `--link-timeout 0.5`, `--rate 50`, `--read-rate 25`.

Add `--imu` on the robot to send BNO055 telemetry. The PC publishes raw SI-unit samples on `/robotis_mini/imu` (`sensor_msgs/Imu`, sensor axes) and the two accelerometer-derived sensor-frame tilt angles on `/robotis_mini/imu_tilt` (radians). Robot CSV logs add `imu_ax..imu_gz` and `imu_tilt_a/b`. These axes are deliberately not mapped to robot forward/left until the fixed mounting orientation is measured. IMU startup selects raw AMG sampling and shutdown restores the previous mode; calibration and offset registers are never written, and no pose is used as zero.

The local rate stabilizer is disabled by default (`--imu-pitch-kd 0 --imu-roll-kd 0`). After the fixed sensor mapping has been measured, select each robot axis with `--imu-pitch-axis/--imu-roll-axis x|y|z` and its direction with `--imu-pitch-sign/--imu-roll-sign -1|1`, then raise the two `kd` values from zero. The controller compares planned and measured torso angular velocity, low-pass filters it (`--imu-cutoff 5`), applies a deadband (`--imu-deadband 0.02` rad/s), and limits corrections with `--imu-max-pitch 2`, `--imu-max-roll 1` (degrees), `--imu-correction-speed 15` (degrees/s), and `--imu-ramp-time 1` (s). `/robotis_mini/imu_stabilizer` reports measured roll/pitch rates, planned roll/pitch rates, and roll/pitch corrections in radians or radians/s, in that order.

## 10. How it works

1. **Detection**: MediaPipe, single person; 12 of 33 landmarks (shoulders, elbows, wrists, hips, knees, ankles).
2. **Retargeting**: limb directions are expressed in the person's torso frame and fitted with bounded least squares. Shoulder limit 160° (a real XL-320 stops at about 150°, the end of its position range); the arm search is limited to 0.35 rad per frame so the solution does not flip. Ankle = thigh + knee and foot roll = hip roll keep the soles parallel to the torso. Smoothing weight 0.3, at most 0.4 rad per frame. Both legs update together or not at all.
3. **Leg stabilizer**: One-Euro filter; legs lock after 0.5 s of standing still, unlock beyond 0.10 rad, and the difference fades in.
4. **Center-of-mass filter**:
   - Single support requires a foot height difference of at least 10 mm for 3 frames in a row and a nearly straight stance leg (human squat < 0.5 rad); below 5 mm it returns to double support.
   - Weight shifts before the leg lifts, with a margin of 10 mm (double) or 8 mm (single); if still unsafe, the legs blend toward the default stance.
   - Squats map onto the robot's own full squat (thigh 44.8°, knee 128.6°): straight line down; up along a hand-posed path on the real robot, straight line in simulation (the path needs the stand-up control below). Single-leg squat depth is at most 0.3.
   - Loaded legs change at most 0.10 rad per update. With the 90° knee limit the simulation squats to about 70%.
5. **Stand-up control** (real robot):
   - Knees rise at most 0.6 rad/s, and their goals lead the measured angle by at most 0.8 rad so they do not snap open.
   - Thighs and ankles follow the measured knees; the torso level correction is at most 0.2 rad (0.1 rad while rising).
   - Knees far behind (lead of at least 0.48 rad) with no progress for 1.5 s: hold 3 s, then retry. In wireless mode the second stall stops the robot (`stalled`).
   - Knees are never straighter than a floor: the start pose (wired, 30° with `stand`) or `--min-knee` (wireless, 30°).
6. **Motion smoothing** (real robot): detection runs at about 13–25 Hz, servo writes at 50 Hz; interpolation and a second-order filter fill the gaps.

## 11. Protection

| Condition | Wired | Wireless |
|---|---|---|
| Median voltage < 6.3 V, 3 checks in a row (1 per second) | Torque off | Torque off |
| Any servo > 65 °C, 3 checks in a row | Torque off | Torque off |
| No complete servo reading for 1 s | Torque off | Torque off |
| Servo overload / overheating shutdown, 3 readings in a row | **Not checked** | Torque off |
| Stand-up fails at start | Torque off, exit | Holds still, torque on |
| PC connection lost | – | Holds pose, torque on |

The wired bridge starts the voltage and temperature checks only after the initial stand-up; the wireless receiver also checks during it.

If the servo bus itself is dead, the torque-off command cannot arrive either: unplug the power.

## 12. Tools

In `src/final_project/tools/`:

| Tool | Purpose |
|---|---|
| `dxl_scan.py` | Scan the servos (read-only) |
| `dxl_monitor.py` | Live online state, load, voltage, temperature, errors (read-only) |
| `servo_errors.py` | Show errors; `--reboot ID` clears a shutdown (that servo loses torque: hold the robot) |
| `dxl_joint_test.py` / `dxl_pose_test.py` | Single-joint direction / whole-body pose test (moves the robot) |
| `joint_test_plan.py` | Expected motions for the calibration |
| `imu_test.py` | BNO055 check on the robot: self-test, rate, noise; `--live` shows the tilt (moves no servos; run on the Orange Pi) |
| `record_pose.py` | Record joint angles while posing by hand; Enter = mark, `q` Enter = finish |
| `replay_commands.py` | Replay .npz commands (`--arms-only --start --end --speed`) |
| `extract_bag.py` → `analyze_run.py` | Extract and analyze a recorded run |
| `record_windows.py` | Record the MuJoCo and camera windows on Windows |
| `export_mass_model.py` | Export mass parameters from the MuJoCo model |
| `test_balance_filter.py` | Simulation test of the center-of-mass filter |
| `test_leg_governor.py` | Simulation test of the stand-up control (needs your own .npz recording) |
| `synthetic_human.py` | Synthetic person used by the tests |

Center-of-mass filter test, without camera or robot:

```bash
cd ~/ws_mini/src/MINI_Upgrade_Kit/mini_ros_simulation
robotis_mini_mujoco/.venv/bin/python3 ../../final_project/tools/test_balance_filter.py \
    robotis_mini_description/urdf/mini_scene.xml ../../final_project/src \
    ../../final_project/tools ../../final_project/config/mini_mass_model.json
```

## 13. Troubleshooting

| Symptom | Fix |
|---|---|
| No `/dev/video0` or `/dev/ttyUSB0` | `usbipd attach` again; the U2D2 needs a data cable |
| Permission denied | Join the `video` and `dialout` groups, then `wsl --shutdown` |
| External camera image is green | Use `camera_source:=win` |
| Streamer connected but no image | Pass the WSL IP to the streamer |
| Image has the wrong orientation | Change `rotate` |
| Imitation never starts | Step back, show the whole body, stand straight, improve the lighting |
| Servos not found | Check power, the 3-pin cable, and other programs using the port |
| Servo shut down / weak knees | Power cycle or `servo_errors.py --reboot ID`; check the voltage |
| Stops on low voltage | Charge the battery or use a 7.5 V adapter |
| `no reply from the robot` / `no reply` | Check the IP, network, `robot_receiver.py`, port and key |
| `the Windows helper stopped` | Check that `python.exe` runs from WSL |
| No CSV in wireless mode | Check/create `robot_log_dir` (default `~/XiangLi_598/recordings`) |

## 14. Known limitations

1. The wired bridge has no overload check.
2. Balance uses the static center of mass and joint angles only, no IMU: fast kicks or pushes can still make the robot fall.
3. Bending at the waist is not imitated, and the arms cannot do "upper arm down, forearm forward".
4. Knees stop at 90° in simulation and about 129° on the real robot, so deep squats differ.
5. The midterm reports in `src/final_project/docs/` describe the state of October 31; where they differ, this README applies.
6. The BNO055 (I2C bus 1, address 0x28) works and raw telemetry is integrated. Angular-rate
   feedback exists but remains disabled until the fixed sensor axes/signs are measured; the
   default gains are zero. The head camera is not used.
7. In simulation of the real-robot control, lifting a leg right after a deep squat is borderline: it fell in 1 of 2 test runs with the current torso leveling limit.
8. On the real robot the leg servos see about 5 V while the knees push hard, with 6.7 V or more still at the arm servos (measured 2026-11-30). Standing up from a full squat can stall for lack of knee torque; check the leg cables and supply.

## 15. Changelog

| Date (2026) | Commit | Content |
|---|---|---|
| 10-31 | a6068ec, 9bfb843, 4c4b69a, 2a59cfb | First version: simulation, wired robot, README |
| 11-27 | 52d7549 | Phone / network camera, image rotation |
| 11-27 | e1c971d, 0684e44 | Robot-style squat, full-squat pose, stance detection, servo monitor |
| 12-01 | kiko | Read-only BNO055 telemetry, bounded rate-feedback controller (off by default), ROS IMU topics, wireless CSV logging and updated phone-camera/Orange-Pi instructions |
| 11-27 | 82b21d5 | Arm stabilization, catkin import fix |
| 11-27 | b847231 | Both legs update together or hold |
| 11-29 | 90efac3 | Stand-up control, video input, servo-loss protection |
| 11-30 | 81c4508 | 160° shoulders, stable lowered arms (from branch `kiko`) |
| 11-30 | 5f46139 | Wireless robot, smoother squats, stand-up from any pose |
| 11-30 | 7fb4c41 | More torso leveling while standing |
| 11-30 | 90f7cb8 | Hand-posed stand-up path only on the real robot |
| 12-01 | 5702b68 | IMU check tool, robot Wi-Fi reconnect script, Chinese notes |

## Copyright

- **Robot upgrade kit — © KIMLAB (Kinetic Intelligent Machine LAB).** The kit design, the assembly video and manual, and everything under `src/MINI_Upgrade_Kit/` (copied from [uiuckimlab/MINI_Upgrade_Kit](https://github.com/uiuckimlab/MINI_Upgrade_Kit)) belong to KIMLAB and remain under the licenses declared there (e.g. Apache 2.0 for `mini_ros_hardware`, BSD for `MINI_CAD`). Only the edits made for this course inside that folder are ours: the assignment-2 edits by Xiang Li and the extended shoulder range of the MuJoCo model by Sihan Du.
- **Code — © Xiang Li and Sihan Du.** The code in `src/final_project/` and `vision/` was written by Xiang Li, except the arm retargeting (elbow limits, continuous arm solution, shoulder range and lowered-arm handling in `pose_retarget.py`) and the catkin import fix, which were written by Sihan Du (GitHub: Kiko-510; branch `kiko`, commits e521730 and 4d18c49; on main 82b21d5 and 81c4508).
- ROBOTIS MINI and Dynamixel are products of ROBOTIS.
