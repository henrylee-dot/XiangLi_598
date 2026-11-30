# Robotis MINI camera motion imitation — technical notes for the presentation

Each section covers one or two slides: **Key points** go on the slide, **Details** are for speaking, **Figure** suggests an illustration.

Sources of the numbers:

| Tag | Meaning |
|---|---|
| [code] | Parameters (or comments, where noted) in the current code |
| [sim] | Simulation rerun with the current code on 2026-11-30 |
| [robot] | Wireless real-robot logs of 2026-11-30: `recordings/robot_*.csv`, `remote_*/frames.npz` (kept locally, not in the repository) |
| [midterm] | Midterm report of 2026-10-31, measured on older code; say so when quoting |

"This update" means commit 7fb4c41 (torso leveling).

## 1. Project overview

**Key points**
- Goal: a MINI humanoid imitates the person in front of an ordinary camera in real time, without falling.
- 16 joints: 3 per arm, 5 per leg.
- One imitation program, three outputs: MuJoCo simulation, wired robot, wireless robot.

**Challenges (solved one by one below)**
- Human and robot differ in joint count, link proportions and joint ranges.
- Vision is noisy and drops out; about 15–19 frames per second.
- XL-320 servos are weak: 0.39 Nm at most, so the knees lag when rising from a deep squat.
- The robot falls: the center of mass must move over the stance foot before the other foot lifts.

## 2. System architecture

**Figure**
```
camera / phone / video
  -> MediaPipe Pose (33 landmarks, 12 used)
  -> retargeting             pose_retarget.py (16 joint angles)
  -> leg jitter removal      leg_stabilizer.py
  -> center-of-mass filter   balance_filter.py
  -> ROS topic /robotis_mini/whole_body_controller/command (JointTrajectory)
       |- MuJoCo simulation
       |- wired:    real_robot_bridge.py -> U2D2 -> 16 x XL-320
       |- wireless: remote_bridge.py -> UDP -> Orange Pi -> U2D2 -> 16 x XL-320
Both real-robot paths also use motion_smoother.py and the stand-up control leg_governor.py
```

**Details**
- Simulation and robot subscribe to the same topic, so the imitation program is unchanged.
- Everything that needs fast feedback (stand-up control, protection) runs in the program that drives the servos; in wireless mode that is the Orange Pi, so it survives a lost link.

## 3. Vision input

**Key points**
- Four sources: local camera, Windows stream (TCP 5600), network camera (HTTP/RTSP), video file.
- Only the newest frame is processed, so latency does not accumulate.

**Details**
- The external camera only offers uncompressed YUYV. Over usbip it lost many packets and the image turned green, so it is captured on Windows and sent as JPEG over TCP.
- Processing frames in order would leave the image about 22 s behind after 60–80 s (estimate); now 0.02 s [midterm].
- MediaPipe takes about 30 ms per frame (median), the whole frame about 60–64 ms; 14.7–17.1 frames per second in wireless runs [robot].
- A video holds its first frame until the robot stands, waits 2 s to settle, then plays at its own speed.

## 4. Retargeting: from human pose to joint angles

**Key points**
- Limb directions are compared, not positions: independent of body height and arm length.
- One bounded nonlinear least-squares problem per limb.

**Method**
1. Torso frame (x forward, y left, z up):
   - z = normalize(shoulder midpoint − hip midpoint)
   - y = normalize(left-side midpoint − right-side midpoint, minus its z component)
   - x = y × z
   - Turning or leaning the whole body cancels out.
2. Forward kinematics (joints q1, q2, q3, segment direction d0 at zero pose):
   - upper segment: u(q) = R1(q1) R2(q2) d0
   - lower segment: l(q) = R1(q1) R2(q2) R3(q3) d0
3. Objective, where u\* and l\* are the human's directions:
   ```
   min |u(q) - u*|^2 + 0.7^2 |l(q) - l*|^2 + 0.05^2 |q - q_prev|^2
   subject to joint limits; arms also |q - q_prev| <= 0.35 rad
   ```
4. Soles parallel to the torso: ankle = thigh + knee, foot roll = hip roll.
5. Output smoothing: new = 0.7 × solution + 0.3 × previous, at most 0.4 rad per frame.

**Details**
- Forward kinematics matches MuJoCo to about 1e-15 [midterm].
- Arm flips: among solutions that fit about equally well, the one nearest the previous frame is chosen.
- Shoulder limit 160°; a real XL-320 stops at about 150° (end of its position range). Below horizontal the shoulder range narrows toward ±30°, so a hanging arm does not jump between two equivalent solutions.
- In one real-robot run on October 31 the left shoulder command jumped by more than 20° in a single frame 31 times [progress report]. The measures above address this; the count has not been repeated since.
- Structural limit: the arms cannot do "upper arm down, forearm forward".

## 5. Start-up gate and lost landmarks

**Key points**
- State machine: waiting → blending → tracking.
- Waiting: full body in view and standing (thighs within 30° of the torso axis) for 25 frames in a row.
- Blending: 25 frames of linear blending into the person's pose.
- Whatever is not visible holds its last pose.

**Details**
- MediaPipe guesses legs outside the image, so leg landmarks must also lie inside it.
- Both legs update only together. Holding just one left one leg straight and one bent, was read as a lifted foot, and made the robot fall.

**Figure:** state machine, three boxes with arrows.

## 6. Leg jitter removal

**Key points**
- Problem: with the person standing still, the detected knees jitter by about 1.6° and the robot rocks with them [code comment].
- One-Euro filter: strong smoothing for slow motion, little for fast motion.
  - cut-off (Hz) = 0.8 + 4.0 × max(0, speed − 0.25), speed in rad/s
- Lock after 0.5 s of standing still; unlock beyond 0.10 rad.

**Details**
- One cut-off for all leg joints keeps ankle = thigh + knee exact.
- On unlocking, the difference fades with a 0.25 s time constant, so nothing jumps.

## 7. Center-of-mass filter (1): lifting a leg

**Key points**
- Every frame computes the whole-body center of mass (CoM) and the sole outlines; the CoM projection must lie inside the support polygon.
- Order: shift the weight → keep the foot down until the shift is done → if still unsafe, retreat toward the default stance.

**Method**
1. CoM: c = Σ mᵢpᵢ / Σ mᵢ (masses exported from the MuJoCo model).
2. Margin = signed distance from the CoM projection to the edge of the support polygon; at least 10 mm (double support) or 8 mm (single).
3. Support state with hysteresis:
   - foot height difference ≥ 10 mm for 3 frames and stance-leg squat < 0.5 rad → single support
   - height difference < 5 mm → double support
4. Weight shift: both legs roll and pitch together with flat soles. Three Newton steps find the shift, limited to 0.5 rad roll, 0.3 rad pitch, 0.03 rad per update.
5. Swing hold and fallback: bisection finds the largest safe fraction.

**Details**
- The CoM moves only just inside the sole edge, not to its center: less roll, so the hip servos can hold it.
- Height differences below the threshold count as detection noise; the higher foot is pressed down.

**Figure:** sole outlines and CoM projection before and after the shift.

## 8. Center-of-mass filter (2): squats

**Key points**
- The human squat is not copied: its nearly horizontal thighs need more knee torque than the robot has to stand up again.
- The robot uses its own squat: the person sets only the depth, the robot sets the path.

**Method**
- Squat amount = min(thigh flexion, knee bend); depth s = min(1, squat amount / 1.22 rad).
- Full robot squat: thigh 44.8°, knee 128.6° (measured on the real robot).
- Down: straight line from upright to the full squat.
- Up: path recorded by posing the robot by hand (hand2):

| Knee (deg) | 0 | 30 | 40 | 50 | 60 | 70 | 80 | 100 | 110 | 130 |
|---|---|---|---|---|---|---|---|---|---|---|
| Thigh (deg) | 0 | 11 | 19 | 25 | 31 | 37 | 40.5 | 42 | 44 | 45 |

- Hip roll fades out with depth; single-leg depth is at most 0.3.
- Loaded-leg joints change at most 0.10 rad per update, all joints of a leg scaled together.
- On the real robot the torso leans up to 4° further forward going down (`squat_lean`).

**Details**
- A full squat lowers the torso by about 50 mm, with the CoM staying 32–42 mm inside the soles [code comment].
- The simulation model stops the knees at 90°, about 70% depth.

**Figure:** thigh-versus-knee curves, straight line (down) and hand-posed path (up).

## 9. Stand-up control (real robot)

**Problem:** the knees carry the load when rising and lagged by up to 47°, while thighs and ankles arrived on time. The soles tilted 38° against the torso and the robot tipped backwards [code comment].

**Four mechanisms**
- **A. Rise speed:** knees at most 0.6 rad/s (about 34°/s); all leg joints move together.
- **B. Follow the measured knee:** where a knee is more bent than commanded, thigh and ankle move along the squat path to match it, keeping the sole parallel to the torso.
- **C. No snapping open:** the knee goal leads the measurement by at most 0.8 rad, and by less the faster the knee extends. A stuck knee once sprang from 96° to 65° in 0.3 s in simulation [code comment].
- **D. Torso leveling:** torso-to-sole angle = thigh + knee − ankle (mirrored signs on the right leg), corrected by a slow integrator: at most 0.2 rad standing, 0.1 rad while rising (this update).

**Stalls:** knees far behind (lead of at least 0.48 rad) with no progress for 1.5 s → give up the lead, hold 3 s, retry. In wireless mode the second stall stops the robot.

**Why the goal must lead:** an XL-320 pushes in proportion to its position error; a goal too close to the measurement leaves it without strength.

## 10. Standing up from any pose

**Key points**
1. Align, 1.2 s: knees stay, thighs and ankles move onto the squat path, the torso becomes level.
2. Rise with the control of section 9, about 3 s.

Failure if the knees make no progress for 3 s or the total exceeds 12 s. Wired: torque off and exit. Wireless: hold still with torque on.

**Details:** interpolating all joints directly used to carry a backward lean (16–48°) all the way up [code comment].

## 11. Motion smoothing (real robot)

**Key points**
- Detection at about 13–25 Hz, servo writes at 50 Hz.
- Linear interpolation between frames plus a critically damped second-order filter, so speed is continuous:
  ```
  x'' = w^2 (g - x) - 2 w x',  w = 25 rad/s, exact discretization
  ```
- Cost: delay of about half a frame interval + 2/w, roughly 0.11 s at a 60 ms interval (estimated, not measured).

## 12. Hardware

**Key points**
- MINI + KIMLAB upgrade kit: Orange Pi Lite 2, U2D2, 16 x XL-320.
- XL-320: Protocol 2.0, 1 Mbps, positions 0–1023, 0.293° per unit, 0.39 Nm at most.
- One sync read of all 16 servos (position, load, voltage, temperature) at 25 Hz; sync write at 50 Hz.
- ticks = center + sign × angle (rad) × 195.38

**Details**
- Calibration: only IDs 1 and 2 (shoulders) turn opposite to the simulation; zero offsets within 2.1° [midterm].
- The BNO055 and head camera are not used yet.

## 13. Wireless architecture

**Key points**
- The PC only sends target angles; the Orange Pi does control and protection.
- JSON over UDP, port 5700, 30 Hz, with session ID, sequence number and key.
- Robot side: Python 3.6, no ROS.

**Figure**
```
WSL: pose_imitation + remote_bridge
  -> win_udp_relay.py on Windows (WSL cannot reach the Windows hotspot)
  -> Wi-Fi -> Orange Pi: robot_receiver.py -> U2D2 -> servos
  <- measured angles, load, voltage, temperature, status
```

**Lost link**
- No data for 0.5 s: hold the pose with torque on; resume when data returns.
- PC program crashed: a new one can take over after 2 s.

**Details**
- Every run is logged to CSV, about 21–22 rows per second [robot].
- Traffic is not encrypted: only for your own hotspot.

## 14. Protection

| Condition | Reaction |
|---|---|
| Median voltage < 6.3 V, 3 checks in a row (1 per second) | Torque off |
| Any servo > 65 °C, 3 checks in a row | Torque off |
| No complete reading for 1 s | Torque off |
| Servo overload / overheating shutdown, 3 readings in a row | Wireless: torque off; wired: not checked |
| Any normal exit | Torque off (hold the robot) |

- The goal is set to the present position before torque on, so nothing jumps.
- The wired bridge starts the voltage and temperature checks only after the initial stand-up.
- "3 in a row" keeps a single misreading or short voltage dip from triggering a stop.

## 15. Results (1): center-of-mass filter in simulation [sim]

| Motion | No filter | Filter (current code) |
|---|---|---|
| Left knee lift 70° | falls at 2.0 s | upright, max tilt 4° |
| Right knee lift 70° | falls at 2.0 s | upright, 3° |
| Left leg step 30° | falls at 3.0 s | upright, 7° |
| Right leg sideways 40° | upright, 7° | upright, 10° |
| Deep squat | falls at 6.5 s | falls at 6.7 s (see below) |
| Medium squat | falls at 6.3 s | falls at 6.6 s (see below) |

- Fall = torso tilt > 45°. The filter takes about 4–8 ms per frame.
- The price is reduced motion: during the knee lifts the lifted leg is held down to 48–50% of the commanded motion at the most restrictive moment, and in the sideways lift the fallback scales both legs to as little as 31%. These are minimum blend factors, not amplitude measurements.

**Must be stated:** this test does not include the stand-up control, which runs only in the real-robot bridges. The deep and medium squats stayed upright (2–3°) in 0684e44 and 81c4508, and fall while standing up since 5f46139. The cause is the hand-posed stand-up path added in 5f46139: with it disabled and everything else unchanged, both squats stay upright again (2°). Do not reuse the midterm statement that all six motions stay upright.

## 16. Results (2): stand-up control in simulation [sim]

- Method: commands from 2 real-robot recordings (`remote_hand2`, `remote_v7`) replayed with knees free to 129°, torque 0.39 / 0.33 Nm, and a constant pull on the torso of 0, −0.2, −0.4 or +0.3 N.
- Result: all 16 cases (2 recordings × 8 conditions) stay upright, torso pitch between −5° and +8°, mean absolute pitch 0.4–1.5°, deepest knee bend 129°.
- Nearly identical before and after this update: no regression seen in these cases.
- Limitation: simulated servos are stiffer than real XL-320s and the thighs do not sag, so the benefit of this update cannot show.

## 17. Results (3): wireless real robot [robot]

| Start | Duration | Mean torso-to-sole angle while following | Knee more bent than commanded, max | Lowest median voltage |
|---|---|---|---|---|
| 04:13 | 90 s | about −4° | 37° | 5.4 V (a stall occurred) |
| 04:15 | 28 s | about −1° | 26° | 5.4 V |
| 04:16 | 59 s | about −3° | 35° | 5.3 V |
| 04:26 | 28 s | about +1° | 30° | 6.2 V |
| 04:27 | 78 s | about +1° | 37° | 5.3 V |

- Positive = leaning forward, negative = backward; computed from joint angles, no IMU.
- Deepest knee bend about 130°; hottest servo 37 °C.
- The file of this update was last modified at 04:24, and the mean backward lean is gone in the two later runs. But motions and voltage differed and the version on the robot was not checked: this is not a controlled comparison.
- Momentary angles still vary widely: about −31° to +28° in the last run.
- Voltage dips to 5.3 V, below the 6.3 V threshold, but not for 3 checks in a row, so the robot did not stop. Power remains the bottleneck.
- A run of about 6 s at 04:26 ended in a fault during the initial stand-up: both knees stuck at about 85° at 95–100% load, median voltage 5.3–5.4 V. Low-voltage or overload protection fits; the log does not keep the fault text.

## 18. Lessons learned

| Symptom | Cause | Solution |
|---|---|---|
| Image lags more and more | Old frames queue up | Keep only the newest frame |
| External camera turns green | usbip packet loss | Stream from Windows |
| Falls when lifting a leg | Weight not shifted | Shift first, then lift |
| Cannot rise from a deep squat | Not enough knee torque | Robot-style squat |
| Suddenly stands on one leg mid-squat | Only one leg updated | Update both legs together |
| Tips backwards when rising | Knees lag, ankles on time | Thighs and ankles follow measured knees |
| Knee snaps open, tips forwards | Too much stored error | Limit the lead |
| Shoulders swing wildly | Two equivalent solutions | Step limit + nearest solution |
| Rocks while standing still | Detection jitter | One-Euro + lock |
| False 67 °C reading | Late reply (6.7 V) read as temperature | One combined read + 3 in a row |
| WSL cannot reach the robot | No access to the hotspot | Forward UDP through Windows |

## 19. Limitations and next steps

**Limitations**
- Static center of mass and joint angles only, no IMU: fast motions and pushes cause falls.
- No overload check in the wired bridge.
- Squats fall while rising in the filter simulation test (section 15).
- Large voltage drop under load.
- No waist bending; structural limits of the arms.

**Next steps (proposed)**
- Fix the squats in simulation: use the straight stand-up path there, or add the stand-up control to the simulation.
- Closed-loop balance with the BNO055.
- Overload check in the wired bridge.
- Long tests with a 7.5 V adapter.
- Compare real-robot data before and after this update with the same video.

## Appendix A: main parameters [code]

| Parameter | Value |
|---|---|
| Landmark visibility threshold | 0.5 |
| Start-up / blending | 25 / 25 frames |
| Output smoothing / limit per frame | 0.3 / 0.4 rad |
| Arm search range per frame | 0.35 rad |
| Foot lifted / down again | 10 mm for 3 frames / 5 mm |
| CoM margin, double / single | 10 / 8 mm |
| Human squat amount for full depth | 1.22 rad |
| Full robot squat | thigh 44.8°, knee 128.6° |
| Knee rise speed | 0.6 rad/s |
| Maximum knee lead | 0.8 rad |
| Knee lead that counts as still rising | 0.3 rad (was 0.14 before this update) |
| Torso leveling limit, standing / rising | 0.2 / 0.1 rad (both were 0.1) |
| Minimum knee bend (real robot, default) | 30° |
| Maximum knee bend | robot 2.25 rad (129°), simulation 90° |
| Joint speed limit (real robot) | 2.0 rad/s |
| Servo write / read | 50 / 25 Hz |

## Appendix B: code map (`src/final_project/src/`)

| File | Role |
|---|---|
| `pose_imitation.py` | Main program: reads images, detects, chains all steps, publishes |
| `pose_retarget.py` | Retargeting and start-up gate (sections 4, 5) |
| `leg_stabilizer.py` | Leg jitter removal (section 6) |
| `balance_filter.py` | CoM filter and squats (sections 7, 8) |
| `leg_governor.py` | Stand-up control (section 9) |
| `stand_up.py` | Standing up from any pose (section 10) |
| `motion_smoother.py` | Motion smoothing (section 11) |
| `real_robot_bridge.py` | Wired bridge |
| `remote_bridge.py`, `win_udp_relay.py`, `robot_receiver.py` | Wireless (section 13) |
| `mini_joints.py` | Joint names, poses, limits, squat path |
