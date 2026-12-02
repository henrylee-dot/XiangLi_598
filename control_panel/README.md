# MINI Control Panel

A browser page for running the project without typing commands. It starts and stops the three launch files, the Windows camera streamer, recordings, the wireless receiver on the robot and the servo tools, and shows their output and live servo readings.

It is a small local server (`server.py`, Python standard library only) that runs the same commands as the main README. It listens on `localhost` only, because anyone who can reach it can move the robot.

## Start it

One-time setup, after the main README's installation and `catkin_make`:

```bash
cd ~/ws_mini
./control_panel/install_shortcut.sh
```

This creates a double-click shortcut: **MINI Control Panel.bat** on the Windows desktop (WSL2), or a **MINI Control Panel** app entry (native Ubuntu). It opens a window that hosts the panel and then opens [http://localhost:8598](http://localhost:8598) in the browser. Closing that window closes the panel and stops any active run (torque off: hold the robot).

Without the shortcut: `~/ws_mini/control_panel/start.sh`.

## What each part does

| Panel section | Same as |
|---|---|
| Run → Simulation / Wired robot / Wireless robot, Start | `roslaunch final_project mujoco_imitation.launch` / `real_imitation.launch` / `remote_imitation.launch` with the chosen arguments |
| Camera choices | `camera_source:=0`, `win`, `http://…`, or a video file path; rotation is `rotate:=` |
| Save per-frame data | `log_file:=recordings/<run>/frames.npz` |
| Robot receiver | `ssh <user@robot> "cd ~/robot_wireless && python3 robot_receiver.py"` (needs SSH key login) |
| Windows camera streamer | `python.exe vision/win_camera_sender.py <index> <WSL IP>` |
| Robot data (rosbag) | `rosbag record -O recordings/<run>/robot.bag …`, then `tools/extract_bag.py` |
| Screen recording | `python.exe tools/record_windows.py screen.mp4 <stop file> <fps>`, then an H.264 copy if `ffmpeg` is installed |
| Servo tools | `tools/dxl_scan.py`, `tools/servo_errors.py`, `tools/dxl_monitor.py` |

Each run gets a folder `recordings/<date>_<time>/` for its recordings. Settings are kept in `control_panel/settings.json` (not tracked).

## Stopping

- **Stop (safe crouch)**, or the space bar: on the real robot it stops `pose_imitation`, lowers the robot along its own squat path into a crouch (`safe_crouch.py`, knees 80° by default, set under "Stop behavior"), waits until the knees get there (at most about 10 s), then sends Ctrl+C to roslaunch, which turns torque off. The robot settles from low down instead of falling from standing. In simulation, Stop just closes the run.
- **EMERGENCY STOP**: Ctrl+C at once, no crouch. Torque goes off and **the robot collapses**. It has no keyboard shortcut, so a stray key press can't trigger it.
- All the safety rules in the main README still apply. Hold or suspend the robot on first runs, and unplug the power if the panel shows **UNPLUG THE POWER**.

The crouch has been checked for joint signs and limits, but not yet on the real robot. Try it the first time with the robot suspended.

## Files

| File | Purpose |
|---|---|
| `server.py` | Local web server and process manager |
| `static/index.html` | The control page |
| `safe_crouch.py` | Crouch before torque off (ROS node, run by the Stop button) |
| `telemetry.py` | Voltage, temperature and knee angles for the status card |
| `start.sh`, `install_shortcut.sh` | Launcher and shortcut installer |

Change the port with `MINI_PANEL_PORT=8600 ./control_panel/start.sh`.
