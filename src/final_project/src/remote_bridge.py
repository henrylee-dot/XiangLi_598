#!/usr/bin/env python3
"""PC side of the wireless robot: joint commands -> UDP -> robot_receiver.py on the robot.

Takes the place of real_robot_bridge.py: same command topic in, same joint_states /
servo_status topics out (measured on the robot). Sends at a fixed rate, also while no new
command arrives, so the robot can tell "no new pose" from "connection lost".

~robot_ip, ~robot_port, ~key   must match robot_receiver.py
~transport  "windows": through a Windows Python helper (WSL cannot reach the Windows
            hotspot itself), "direct": plain UDP
"""
import json
import os
import socket
import subprocess
import threading
import time
import uuid

import rospy
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float32MultiArray
from trajectory_msgs.msg import JointTrajectory

import sys  # noqa: E402
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from mini_joints import JOINT_NAMES  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))


class Direct:
    def __init__(self, ip, port):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.connect((ip, port))

    def send(self, data):
        try:
            self.sock.send(data)
        except OSError:
            pass

    def receive(self):
        while True:
            try:
                return self.sock.recv(8192)
            except OSError:
                time.sleep(0.1)

    def close(self):
        self.sock.close()


class ViaWindows:
    def __init__(self, ip, port, python='python.exe'):
        script = subprocess.check_output(
            ['wslpath', '-w', os.path.join(HERE, 'win_udp_relay.py')]).decode().strip()
        # own process group: Ctrl+C must not kill it before the stop message is sent
        self.proc = subprocess.Popen([python, '-u', script, ip, str(port)], cwd='/mnt/c',
                                     stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                     start_new_session=True)
        self.lock = threading.Lock()

    def send(self, data):
        with self.lock:
            try:
                self.proc.stdin.write(data + b'\n')
                self.proc.stdin.flush()
            except (OSError, ValueError):
                pass

    def receive(self):
        return self.proc.stdout.readline()  # b'' when the helper is gone

    def close(self):
        try:
            self.proc.stdin.close()
            self.proc.wait(2)
        except Exception:  # noqa: BLE001
            self.proc.kill()


class RemoteBridge:
    def __init__(self):
        ip = rospy.get_param('~robot_ip')
        port = int(rospy.get_param('~robot_port', 5700))
        self.key = str(rospy.get_param('~key', 'mini'))
        self.rate = rospy.get_param('~rate', 30.0)
        self.session, self.seq, self.goal = uuid.uuid4().hex, 0, None
        self.status, self.last_reply, self.connected = '', 0.0, False
        folder = os.path.expanduser(rospy.get_param('~log_dir', '~/ws_mini/recordings'))
        self.names, self.log = [], None
        if os.path.isdir(folder):
            path = os.path.join(folder, time.strftime('robot_%Y%m%d_%H%M%S.csv'))
            self.log = open(path, 'w')
            rospy.loginfo("remote_bridge: robot log %s", path)
        rospy.set_param('/real_robot_bridge/starting', True)  # pose_imitation waits with a video
        self.js_pub = rospy.Publisher('/robotis_mini/joint_states', JointState, queue_size=1)
        self.status_pub = rospy.Publisher('/robotis_mini/servo_status', Float32MultiArray,
                                          queue_size=1)
        self.imu_pub = rospy.Publisher('/robotis_mini/imu', Imu, queue_size=1)
        self.tilt_pub = rospy.Publisher('/robotis_mini/imu_tilt', Float32MultiArray,
                                        queue_size=1)
        self.stabilizer_pub = rospy.Publisher('/robotis_mini/imu_stabilizer',
                                              Float32MultiArray, queue_size=1)
        transport = rospy.get_param('~transport', 'windows')
        self.link = ViaWindows(ip, port) if transport == 'windows' else Direct(ip, port)
        rospy.Subscriber('/robotis_mini/whole_body_controller/command', JointTrajectory,
                         self.command_cb, queue_size=1)
        threading.Thread(target=self.receive_loop, daemon=True).start()
        rospy.loginfo("remote_bridge: sending to %s:%d (%s)", ip, port, transport)

    def record(self, status, state, sent, imu):
        """Every reply of the robot goes to a CSV: no separate rosbag needed."""
        if self.log is None:
            return
        if not self.names:
            self.names = list(state)
            self.log.write(','.join(['t', 'status'] + ['%s_%s' % (k, n) for k in (
                'pos', 'load', 'volt', 'temp') for n in self.names]
                + ['sent_' + n for n in JOINT_NAMES] + ['goal_' + n for n in JOINT_NAMES]
                + ['imu_ax', 'imu_ay', 'imu_az', 'imu_gx', 'imu_gy', 'imu_gz',
                   'imu_tilt_a', 'imu_tilt_b', 'imu_rate_roll', 'imu_rate_pitch',
                   'imu_desired_roll', 'imu_desired_pitch', 'imu_correction_roll',
                   'imu_correction_pitch']) + '\n')
        goal = self.goal or {}
        row = ['%.3f' % time.time(), status.split(':')[0]]
        row += ['%g' % state[n][k] for k in range(4) for n in self.names]
        row += ['%g' % v for v in (sent if len(sent) == 16 else [float('nan')] * 16)]
        row += ['%.4f' % goal.get(n, float('nan')) for n in JOINT_NAMES]
        values = ((imu.get('accel', []) + imu.get('gyro', []) + imu.get('tilt', []))
                  if imu else [])
        row += ['%g' % v for v in (values if len(values) == 8 else [float('nan')] * 8)]
        stabilizer = imu.get('stabilizer', []) if imu else []
        row += ['%g' % v for v in (stabilizer if len(stabilizer) == 6
                                   else [float('nan')] * 6)]
        self.log.write(','.join(row) + '\n')
        self.log.flush()

    def command_cb(self, msg):
        if msg.points:
            self.goal = dict(zip(msg.joint_names, msg.points[-1].positions))

    def send(self, **extra):
        self.seq += 1
        m = dict(key=self.key, session=self.session, seq=self.seq, **extra)
        if self.goal:
            m['q'] = {n: round(v, 5) for n, v in self.goal.items()}
        self.link.send(json.dumps(m).encode())

    def receive_loop(self):
        while not rospy.is_shutdown():
            data = self.link.receive()
            if not data:
                if not rospy.is_shutdown():
                    rospy.logerr("remote_bridge: the Windows helper stopped")
                return
            try:
                m = json.loads(data.decode())
                state, status = m['state'], m['status']
            except (ValueError, KeyError):
                continue
            self.last_reply = time.monotonic()
            if status != self.status:
                self.status = status
                bad = status.startswith(('fault', 'refused', 'stalled'))
                (rospy.logerr if bad else rospy.loginfo)("remote_bridge: robot %s", status)
                rospy.set_param('/real_robot_bridge/starting', status != 'following')
            if len(state) == 16:
                names = list(state)
                imu = m.get('imu')
                self.record(status, state, m.get('sent') or [], imu)
                js = JointState(name=names, position=[state[n][0] for n in names],
                                effort=[state[n][1] for n in names])
                js.header.stamp = rospy.Time.now()
                self.js_pub.publish(js)
                self.status_pub.publish(Float32MultiArray(
                    data=[state[n][k] for k in (2, 3) for n in names]))
                if imu and all(len(imu.get(k, [])) == n for k, n in (
                        ('accel', 3), ('gyro', 3), ('tilt', 2))):
                    stamp = rospy.Time.now()
                    msg = Imu()
                    msg.header.stamp = stamp
                    msg.header.frame_id = 'bno055_sensor'
                    msg.orientation_covariance[0] = -1.0
                    msg.linear_acceleration.x, msg.linear_acceleration.y, \
                        msg.linear_acceleration.z = imu['accel']
                    msg.angular_velocity.x, msg.angular_velocity.y, \
                        msg.angular_velocity.z = imu['gyro']
                    self.imu_pub.publish(msg)
                    self.tilt_pub.publish(Float32MultiArray(data=imu['tilt']))
                    if len(imu.get('stabilizer', [])) == 6:
                        self.stabilizer_pub.publish(Float32MultiArray(
                            data=imu['stabilizer']))

    def run(self):
        rate = rospy.Rate(self.rate)
        while not rospy.is_shutdown():
            self.send()
            ok = time.monotonic() - self.last_reply < 1.0
            if ok != self.connected:
                self.connected = ok
                (rospy.loginfo if ok else rospy.logwarn)(
                    "remote_bridge: %s", "robot connected" if ok else "no reply from the robot")
            elif not ok:
                rospy.logwarn_throttle(5, "remote_bridge: no reply (robot_receiver.py running?)")
            try:
                rate.sleep()
            except rospy.ROSInterruptException:
                break

    def shutdown(self):
        for _ in range(10):
            self.send(stop=True)
            time.sleep(0.03)
        self.link.close()


def main():
    rospy.init_node('remote_bridge')
    bridge = RemoteBridge()
    try:
        bridge.run()
    finally:
        bridge.shutdown()


if __name__ == '__main__':
    main()
