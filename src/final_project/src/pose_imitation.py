#!/usr/bin/env python3
"""Camera pose imitation: MediaPipe body pose -> Robotis MINI joint trajectory.

Reads the laptop camera, detects the human pose with MediaPipe, retargets it to
the MINI's 16 joints (pose_retarget.py) and streams short JointTrajectory goals
to /robotis_mini/whole_body_controller/command. Left maps to left.

Run after the simulator is up (see launch/mujoco_imitation.launch). Press q in
the camera window to quit; Backspace in the MuJoCo viewer resets the robot.

Camera source (~camera_source):
  "0", "1", ...  a /dev/videoN camera passed into WSL. Laptop camera:
                 usbipd attach --wsl --busid 1-3   (Windows PowerShell)
  "win"          external USB 2.0 PC Cam captured on Windows and pushed over
                 TCP 5600 (it cannot go through usbipd). Start the sender:
                 python.exe "$(wslpath -w ~/ws_mini/vision/win_camera_sender.py)" \
                     0 $(hostname -I | cut -d' ' -f1)
                 (pass the WSL IP: via 127.0.0.1 wslrelay sometimes accepts
                 the connection without forwarding it, so no frames arrive)
                 The PC Cam is mounted upside down, so frames are rotated 180.
  "http://...", "rtsp://..."
                 a network camera, e.g. a phone IP-camera app on the same
                 network (DroidCam: http://<phone-ip>:4747/video).
  "/path/to/video.mp4", "~/video.mp4"
                 a recorded video. Its first frame (must show a standing person) is
                 held until the robot stands and follows that pose, then it plays
                 once at its own speed; afterwards the robot holds its pose.
~rotate (0/90/180/270, clockwise) turns the image; default 180 for "win",
otherwise 0. A phone held upright usually needs 90 or 270.
See ~/ws_mini/vision/human_pose.py for the full camera notes.
"""
import os
import sys
import time

import cv2
import mediapipe as mp
import numpy as np
import rospy
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

# catkin_install_python runs this file through a relay in devel/lib.  Put the
# real source directory on sys.path so its sibling modules remain importable.
SOURCE_DIR = os.path.dirname(os.path.abspath(__file__))
if SOURCE_DIR not in sys.path:
    sys.path.insert(0, SOURCE_DIR)

from balance_filter import BalanceFilter
from pose_retarget import JOINT_NAMES, START_POSES, Retargeter
from leg_stabilizer import LegStabilizer
from network_stream import NetworkStream
from video_file import VideoFile
from windows_stream import WindowsStream

BaseOptions = mp.tasks.BaseOptions
PoseLandmarker = mp.tasks.vision.PoseLandmarker
PoseLandmarkerOptions = mp.tasks.vision.PoseLandmarkerOptions
RunningMode = mp.tasks.vision.RunningMode

# Main body connections (same as vision/human_pose.py)
CONNECTIONS = [
    (11, 12), (11, 13), (13, 15), (12, 14), (14, 16), (11, 23),
    (12, 24), (23, 24), (23, 25), (25, 27), (24, 26), (26, 28),
]
BODY_POINTS = sorted({i for pair in CONNECTIONS for i in pair})


# ~rotate value (degrees clockwise) -> cv2.rotate code
ROTATIONS = {0: None, 90: cv2.ROTATE_90_CLOCKWISE, 180: cv2.ROTATE_180,
             270: cv2.ROTATE_90_COUNTERCLOCKWISE}


def open_camera(index):
    cap = cv2.VideoCapture(index)
    # MJPG keeps bandwidth low enough for WSL2 usbip passthrough
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    return cap


def camera_hint(index):
    device = f"/dev/video{index}"
    if not os.path.exists(device):
        return (f"没有 {device}：摄像头没挂载到 WSL。请在 Windows PowerShell 运行：\n"
                "    usbipd attach --wsl --busid 1-3")
    if not os.access(device, os.R_OK):
        return f"没有 {device} 读权限：先 wsl --shutdown 重开 WSL（video 组生效）"
    return "摄像头打开了但读不到画面，检查是否被别的程序占用"


def draw_skeleton(frame, landmarks):
    height, width = frame.shape[:2]
    for start, end in CONNECTIONS:
        p1, p2 = landmarks[start], landmarks[end]
        if p1.visibility > 0.5 and p2.visibility > 0.5:
            cv2.line(frame, (int(p1.x * width), int(p1.y * height)),
                     (int(p2.x * width), int(p2.y * height)), (255, 255, 255), 2)
    for i in BODY_POINTS:
        lm = landmarks[i]
        if lm.visibility > 0.5:
            cv2.circle(frame, (int(lm.x * width), int(lm.y * height)), 4, (0, 255, 0), -1)


def lean_torso(cmd, lean):
    """cmd with the whole body above the ankles pitched by lean (rad, + = forward)."""
    cmd = dict(cmd)
    cmd['l_ankle_joint'] = float(np.clip(cmd['l_ankle_joint'] - lean, -1.5708, 1.5708))
    cmd['r_ankle_joint'] = float(np.clip(cmd['r_ankle_joint'] + lean, -1.5708, 1.5708))
    return cmd


def bow_torso(cmd, lean):
    """cmd with only the torso pitched forward by lean (rad), by the thighs; legs stay."""
    cmd = dict(cmd)
    cmd['l_thigh_joint'] = float(np.clip(cmd['l_thigh_joint'] + lean, -0.86, 1.5708))
    cmd['r_thigh_joint'] = float(np.clip(cmd['r_thigh_joint'] - lean, -1.5708, 0.86))
    return cmd


class FrameLogger:
    """Per-frame timing, landmarks and commands, saved to an .npz for analysis.

    Saved every few seconds and on shutdown so a killed run still leaves data.
    """

    def __init__(self, path, save_every=5.0):
        self.path = path
        self.save_every = save_every
        self.last_save = time.time()
        self.rows = {k: [] for k in ('t_read', 't_done', 'detect_ms', 'skipped', 'world',
                                     'vis', 'image_xy', 'cmd', 'cmd_raw', 'state', 'stance')}

    def add(self, t_read, t_done, detect_ms, skipped, world, vis, image_xy, cmd, cmd_raw,
            state, stance):
        nan = np.full
        self.rows['t_read'].append(t_read)
        self.rows['t_done'].append(t_done)
        self.rows['detect_ms'].append(detect_ms)
        self.rows['skipped'].append(skipped)
        self.rows['world'].append(world if world is not None else nan((33, 3), np.nan))
        self.rows['vis'].append(vis if vis is not None else nan(33, np.nan))
        self.rows['image_xy'].append(image_xy if image_xy is not None else nan((33, 2), np.nan))
        self.rows['cmd'].append([cmd[n] for n in JOINT_NAMES] if cmd else nan(16, np.nan))
        self.rows['cmd_raw'].append([cmd_raw[n] for n in JOINT_NAMES] if cmd_raw else nan(16, np.nan))
        self.rows['state'].append(state)
        self.rows['stance'].append(stance)
        if t_done - self.last_save > self.save_every:
            self.save()

    def save(self):
        self.last_save = time.time()
        tmp = self.path + '.tmp.npz'
        np.savez(tmp, joint_names=JOINT_NAMES,
                 **{k: np.array(v) for k, v in self.rows.items()})
        os.replace(tmp, self.path)


def main():
    rospy.init_node('pose_imitation')
    # Default: <workspace>/vision/, found relative to this file (src/final_project/src/)
    workspace = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..')
    model_path = os.path.expanduser(rospy.get_param(
        '~model_path', os.path.join(workspace, 'vision', 'pose_landmarker_full.task')))
    camera_source = str(rospy.get_param('~camera_source', '0'))
    use_windows_stream = camera_source == 'win'
    use_network_stream = camera_source.startswith(('http://', 'https://', 'rtsp://'))
    use_video_file = not (use_windows_stream or use_network_stream or camera_source.isdigit())
    rotation = ROTATIONS[int(rospy.get_param('~rotate', 180 if use_windows_stream else 0)) % 360]
    show_window = rospy.get_param('~show_window', True)
    # Trajectory duration per command; the sim interpolates toward each new goal
    goal_time = rospy.get_param('~goal_time', 0.1)
    log_file = os.path.expanduser(rospy.get_param('~log_file', ''))
    # Static center-of-mass safety filter on the leg commands (balance_filter.py)
    balance = None
    if rospy.get_param('~balance_filter', True):
        balance = BalanceFilter(
            os.path.expanduser(rospy.get_param(
                '~mass_model', os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                            '..', 'config', 'mini_mass_model.json'))),
            # knee flexion limit: 90 deg in the MuJoCo model, ~129 deg on the real robot
            max_knee=rospy.get_param('~max_knee', 1.5708),
            # hand-posed path while standing up: real robot only (needs leg_governor.py)
            rise_path=rospy.get_param('~rise_path', False))
    logger = FrameLogger(log_file) if log_file else None
    # s between following the first video frame and playing the video
    video_settle = rospy.get_param('~video_settle', 2.0)
    tracking_since = None
    retargeter = Retargeter(
        visibility=rospy.get_param('~visibility', 0.5),
        smoothing=rospy.get_param('~smoothing', 0.3),
        max_step=rospy.get_param('~max_step', 0.4),
        imitate_legs=rospy.get_param('~imitate_legs', True),
        start_pose=START_POSES[rospy.get_param('~start_pose', 'default')],
    )

    # Torso pitch relative to the soles, deg, + = forward (robot posed by hand: about -4)
    torso_lean = np.radians(rospy.get_param('~torso_lean', 0.0))
    # Extra forward pitch of the torso going down, deg at full depth: the robot leans back there
    squat_lean, lean_now, lean_t = np.radians(rospy.get_param('~squat_lean', 0.0)), 0.0, None
    stabilizer = LegStabilizer() if rospy.get_param('~leg_stabilize', True) else None

    pub = rospy.Publisher('/robotis_mini/whole_body_controller/command',
                          JointTrajectory, queue_size=1)

    options = PoseLandmarkerOptions(
        base_options=BaseOptions(model_asset_path=model_path),
        running_mode=RunningMode.VIDEO,
        num_poses=1,
        min_pose_detection_confidence=0.5,
        min_pose_presence_confidence=0.5,
        min_tracking_confidence=0.5,
    )

    if use_windows_stream:
        cap = WindowsStream(5600)
    elif use_network_stream:
        cap = NetworkStream(camera_source)
    elif use_video_file:
        cap = VideoFile(camera_source)
        rospy.loginfo("pose_imitation: video %.1f s at %.0f fps, waiting for the robot",
                      cap.duration, cap.fps)
        # The real bridge publishes while it stands up; the start-up pose hold in the video
        # must not be over before it follows commands
        while not rospy.is_shutdown() and pub.get_num_connections() == 0:
            time.sleep(0.1)
        rospy.wait_for_message('/robotis_mini/joint_states', JointState)
        while not rospy.is_shutdown() and rospy.get_param('/real_robot_bridge/starting', False):
            time.sleep(0.1)
    else:
        cap = open_camera(int(camera_source))
    rospy.loginfo("pose_imitation: camera %s, model %s, legs %s, balance filter %s",
                  camera_source, model_path, retargeter.imitate_legs, balance is not None)

    with PoseLandmarker.create_from_options(options) as detector:
        start_time = time.perf_counter()
        while not rospy.is_shutdown():
            ret, frame = cap.read()
            if not ret and (use_windows_stream or use_network_stream):
                # Sender away or camera unplugged: keep waiting, robot holds its pose
                if show_window and cv2.waitKey(1) & 0xFF == ord("q"):
                    break
                continue
            if not ret and use_video_file:
                rospy.loginfo("pose_imitation: video finished, robot holds its last pose")
                break
            if not ret:
                rospy.logerr("Failed to read camera.\n%s", camera_hint(int(camera_source)))
                break
            t_read = time.time()
            if rotation is not None:
                frame = cv2.rotate(frame, rotation)

            rgb_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb_frame)
            timestamp_ms = int((time.perf_counter() - start_time) * 1000)
            result = detector.detect_for_video(mp_image, timestamp_ms)
            detect_ms = (time.time() - t_read) * 1000
            points = vis = image_xy = cmd = cmd_raw = None
            if use_video_file and not cap.playing:
                if retargeter.state != retargeter.TRACKING:
                    tracking_since = None
                elif tracking_since is None:
                    tracking_since = t_read
                elif t_read - tracking_since > video_settle:
                    rospy.loginfo("pose_imitation: robot follows the first frame, playing the video")
                    cap.play()

            status = "no person"
            if not (result.pose_landmarks and result.pose_world_landmarks):
                retargeter.lost()
            else:
                landmarks = result.pose_landmarks[0]
                world = result.pose_world_landmarks[0]
                points = np.array([[lm.x, lm.y, lm.z] for lm in world])
                # Image-space visibility is the reliable one; world landmarks copy it
                vis = np.array([lm.visibility for lm in landmarks])
                image_xy = np.array([[lm.x, lm.y] for lm in landmarks])
                cmd = cmd_raw = retargeter.update(points, vis, image_xy)
                if stabilizer:
                    cmd = stabilizer.update(cmd, t_read)
                if balance:
                    cmd = balance.update(cmd)
                if balance and squat_lean and retargeter.imitate_legs:
                    step = np.radians(20.0) * min(0.2, t_read - (lean_t or t_read))
                    lean_t = t_read
                    lean_now += float(np.clip(squat_lean * balance.info['down'] - lean_now, -step, step))
                    cmd = bow_torso(cmd, lean_now)
                if torso_lean and retargeter.imitate_legs:
                    cmd = lean_torso(cmd, torso_lean)

                msg = JointTrajectory()
                msg.joint_names = JOINT_NAMES
                point = JointTrajectoryPoint()
                point.positions = [cmd[n] for n in JOINT_NAMES]
                point.time_from_start = rospy.Duration(goal_time)
                msg.points.append(point)
                pub.publish(msg)

                if retargeter.state == retargeter.WAITING:
                    status = "stand with full body in view %d/%d" % (
                        retargeter.progress, retargeter.start_frames)
                elif retargeter.state == retargeter.BLENDING:
                    status = "starting %d/%d" % (retargeter.progress, retargeter.blend_frames)
                else:
                    legs_seen = retargeter._visible(vis, (25, 26, 27, 28), image_xy)
                    status = "tracking" + ("" if legs_seen else " (legs not in view, holding)")
                if use_video_file and not cap.playing:
                    status += "  (video paused)"
                if balance:
                    status += "  [support: %s]" % balance.info['stance']
                draw_skeleton(frame, landmarks)

            if show_window:
                cv2.putText(frame, status, (10, 25), cv2.FONT_HERSHEY_SIMPLEX,
                            0.7, (0, 255, 255), 2)
                cv2.imshow("Pose Imitation", frame)
                key = cv2.waitKey(1) & 0xFF
            if logger:
                logger.add(t_read, time.time(), detect_ms, getattr(cap, 'skipped', 0),
                           points, vis, image_xy, cmd, cmd_raw,
                           retargeter.state if cmd else 'no person',
                           balance.info.get('stance', '') if balance else '')
            if show_window and key == ord("q"):
                break

    if logger:
        logger.save()
        rospy.loginfo("pose_imitation: log saved to %s", log_file)
    cap.release()
    cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
