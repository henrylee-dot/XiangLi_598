#!/usr/bin/env python3
"""Real Robotis MINI bridge: joint commands -> 16 XL-320 servos through the U2D2.

Subscribes to the same topic the MuJoCo simulator listens on
(/robotis_mini/whole_body_controller/command, JointTrajectory; the last point of
each message is the target), so pose_imitation.py drives the real robot unchanged.
Publishes measured joint angles on /robotis_mini/joint_states.

Safety:
- start: goal = present position before torque on, then a slow move to ~start_pose
- every joint clipped to the simulator's range (knees to ~max_knee, which the real
  robot exceeds) and rate limited (~max_joint_speed)
- battery voltage / servo temperature checked every second; torque off on fault
  (voltage: median over servos, low for low_voltage_secs in a row, because the
  bus sags well below the resting voltage while all servos push at once;
  temperature: too hot for the same number of checks in a row, so one corrupted
  read cannot stop the robot)
- legs stand up slowly and follow the measured knees (leg_governor.py, ~leg_sync)
- no complete servo reading for ~comm_timeout seconds: torque off. If the bus itself is
  dead the torque-off command cannot arrive either: be ready to unplug the power
- Ctrl+C (or any exit) turns torque off: hold the robot before stopping

/robotis_mini/joint_states carries position and, as effort, the servos' own load estimate
(% of maximum, not a measured torque); /robotis_mini/servo_status the voltages and
temperatures in the same joint order (16 volts, then 16 degC).

Angles follow the simulator's joint conventions; config/real_robot_calibration.yaml
maps them to servo ticks (id, sign, center).
"""
import os
import sys
import threading
import time

import numpy as np
import rospy
import yaml
from dynamixel_sdk import (COMM_SUCCESS, GroupSyncRead, GroupSyncWrite, PacketHandler,
                           PortHandler)
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32MultiArray
from trajectory_msgs.msg import JointTrajectory

# Keep sibling modules importable when catkin executes this source via its
# generated devel/lib relay script.
SOURCE_DIR = os.path.dirname(os.path.abspath(__file__))
if SOURCE_DIR not in sys.path:
    sys.path.insert(0, SOURCE_DIR)

from balance_filter import limits_with_knee
from leg_governor import LegGovernor, bend, keep_bent
from motion_smoother import MotionSmoother
from stand_up import StandUp
from pose_retarget import JOINT_NAMES, START_POSES

BROADCAST_ID = 254
# XL-320 control table (Protocol 2.0)
ADDR_TORQUE_ENABLE = 24
ADDR_LED = 25
ADDR_GOAL_POSITION = 30
ADDR_MOVING_SPEED = 32
ADDR_PRESENT_POSITION = 37
ADDR_PRESENT_LOAD = 41
ADDR_PRESENT_VOLTAGE = 45
ADDR_PRESENT_TEMPERATURE = 46
STATE_LENGTH = 10  # 37..46: position, speed, load, (reserved), voltage, temperature


class RealRobotBridge:
    def __init__(self):
        here = os.path.dirname(os.path.abspath(__file__))
        calib_path = os.path.expanduser(rospy.get_param(
            '~calibration', os.path.join(here, '..', 'config', 'real_robot_calibration.yaml')))
        with open(calib_path) as f:
            self.cal = yaml.safe_load(f)
        self.rate = rospy.get_param('~rate', 50.0)                # servo write rate, Hz
        self.max_speed = rospy.get_param('~max_joint_speed', 2.0)  # rad/s per joint
        self.limits = limits_with_knee(rospy.get_param('~max_knee', 1.5708))
        self.startup_time = rospy.get_param('~startup_time', 3.0)  # s to reach start_pose
        self.start_pose = START_POSES[rospy.get_param('~start_pose', 'default')]
        # V, under load: the bus sits ~0.5-1 V below the resting battery voltage while
        # the servos hold a pose; XL-320 works from 6 V and the pack has its own cutoff
        self.min_voltage = rospy.get_param('~min_voltage', 6.3)
        self.low_voltage_secs = rospy.get_param('~low_voltage_secs', 3)  # consecutive 1 s checks
        self.low_voltage_count = 0
        self.max_temperature = rospy.get_param('~max_temperature', 65)  # degC
        self.hot_count = 0

        self.names = list(self.cal['joints'])
        self.ids = {n: self.cal['joints'][n]['id'] for n in self.names}
        self.port = PortHandler(self.cal['port'])
        self.packet = PacketHandler(self.cal['protocol'])
        if not self.port.openPort() or not self.port.setBaudRate(self.cal['baudrate']):
            raise rospy.ROSInitException(
                f"cannot open {self.cal['port']} (is the U2D2 attached with usbipd?)")
        self.writer = GroupSyncWrite(self.port, self.packet, ADDR_GOAL_POSITION, 2)
        self.reader = GroupSyncRead(self.port, self.packet, ADDR_PRESENT_POSITION, STATE_LENGTH)
        for n in self.names:
            self.reader.addParam(self.ids[n])

        self.read_rate = rospy.get_param('~read_rate', 25.0)       # servo readings, Hz
        self.comm_timeout = rospy.get_param('~comm_timeout', 1.0)  # s without a reading -> stop
        self.governor = LegGovernor(self.limits,
                                    max_rise_speed=rospy.get_param('~max_rise_speed', 0.6))
        # Continuous motion between camera frames; 0 = jump from target to target
        omega = rospy.get_param('~smooth_omega', 25.0)
        self.smoother = MotionSmoother(omega) if omega > 0 else None
        self.leg_sync = rospy.get_param('~leg_sync', True)
        self.state, self.state_time = {}, 0.0   # last complete reading: name -> dict
        self.lock = threading.Lock()
        self.target = None           # latest commanded angles (dict), None until first command
        self.cmd = None              # angles actually being sent (rate limited)
        self.js_pub = rospy.Publisher('/robotis_mini/joint_states', JointState, queue_size=1)
        self.status_pub = rospy.Publisher('/robotis_mini/servo_status', Float32MultiArray, queue_size=1)
        rospy.Subscriber('/robotis_mini/whole_body_controller/command', JointTrajectory,
                         self.command_cb, queue_size=1)

    # ---------- conversions ----------
    def to_ticks(self, name, angle):
        j = self.cal['joints'][name]
        ticks = j['center'] + j['sign'] * angle * self.cal['units_per_rad']
        return int(np.clip(round(ticks), 0, 1023))

    def to_angle(self, name, ticks):
        j = self.cal['joints'][name]
        return (ticks - j['center']) / (j['sign'] * self.cal['units_per_rad'])

    # ---------- servo I/O ----------
    def _retry(self, fn, *args, tries=3):
        for _ in range(tries):
            out = fn(self.port, *args)
            if out[-2] == COMM_SUCCESS:
                return out
            time.sleep(0.005)
        raise IOError(f"{fn.__name__}{args} failed: {self.packet.getTxRxResult(out[-2])}")

    def read_state(self):
        """One sync read of all servos; True when complete (stored in self.state)."""
        if self.reader.txRxPacket() != COMM_SUCCESS:
            return False
        state = {}
        for n in self.names:
            get = lambda addr, size: self.reader.getData(self.ids[n], addr, size)
            load = get(ADDR_PRESENT_LOAD, 2)
            # bit 10 is the direction (1 = clockwise = negative ticks)
            load = (load % 1024) / 10.23 * (-1 if load >= 1024 else 1) * self.cal['joints'][n]['sign']
            state[n] = dict(pos=self.to_angle(n, get(ADDR_PRESENT_POSITION, 2)), load=load,
                            volt=get(ADDR_PRESENT_VOLTAGE, 1) / 10,
                            temp=get(ADDR_PRESENT_TEMPERATURE, 1))
        self.state, self.state_time = state, time.monotonic()
        return True

    def measured(self, max_age=0.3):
        """Measured joint angles, or None when there is no recent reading."""
        if not self.state or time.monotonic() - self.state_time > max_age:
            return None
        return {n: v['pos'] for n, v in self.state.items()}

    def write_goals(self, angles):
        self.writer.clearParam()
        for n in self.names:
            t = self.to_ticks(n, angles[n])
            self.writer.addParam(self.ids[n], [t & 0xFF, (t >> 8) & 0xFF])
        self.writer.txPacket()  # sync write has no status reply

    def torque(self, on):
        """Returns the joints that did not confirm."""
        failed = []
        if not on:  # broadcast first: reaches every servo even if some no longer answer
            for _ in range(3):
                self.packet.write1ByteTxOnly(self.port, BROADCAST_ID, ADDR_TORQUE_ENABLE, 0)
                time.sleep(0.005)
        for n in self.names:
            try:
                self._retry(self.packet.write1ByteTxRx, self.ids[n], ADDR_TORQUE_ENABLE, int(on))
            except IOError as e:
                failed.append(n)
                rospy.logerr("torque %s failed for %s: %s", on, n, e)
        return failed

    def check_health(self):
        """Lowest voltage and highest temperature over all servos; torque off on fault."""
        volts = [v['volt'] for v in self.state.values()]
        temps = [v['temp'] for v in self.state.values()]
        volt = float(np.median(volts)) if volts else None
        if volt is not None and volt < self.min_voltage:
            self.low_voltage_count += 1
            rospy.logwarn("real_robot_bridge: bus voltage %.1f V (low %d/%d)",
                          volt, self.low_voltage_count, self.low_voltage_secs)
            if self.low_voltage_count >= self.low_voltage_secs:
                raise RuntimeError(f"battery low: {volt:.1f} V < {self.min_voltage} V "
                                   f"for {self.low_voltage_count} s")
        else:
            self.low_voltage_count = 0
        # Temperature changes slowly: a real overheat stays for several checks in a row,
        # a corrupted read does not
        if temps and max(temps) > self.max_temperature:
            self.hot_count += 1
            hot = self.names[int(np.argmax(temps))]
            rospy.logwarn("real_robot_bridge: %s at %d C (hot %d/%d)",
                          hot, max(temps), self.hot_count, self.low_voltage_secs)
            if self.hot_count >= self.low_voltage_secs:
                raise RuntimeError(f"servo too hot: {hot} {max(temps)} C")
        else:
            self.hot_count = 0
        return volt, (max(temps) if temps else None)

    # ---------- ROS ----------
    def command_cb(self, msg):
        if not msg.points:
            return
        point = msg.points[-1]
        with self.lock:
            target = dict(self.target or self.start_pose)
            for n, v in zip(msg.joint_names, point.positions):
                if n in self.limits and np.isfinite(v):
                    target[n] = float(np.clip(v, *self.limits[n]))
            self.target = target

    def publish_state(self):
        names = [n for n in JOINT_NAMES if n in self.state]
        msg = JointState()
        msg.header.stamp = rospy.Time.now()
        msg.name = names
        msg.position = [self.state[n]['pos'] for n in names]
        msg.effort = [self.state[n]['load'] for n in names]
        self.js_pub.publish(msg)
        self.status_pub.publish(Float32MultiArray(
            data=[self.state[n][k] for k in ('volt', 'temp') for n in names]))

    def startup(self):
        rospy.set_param('~starting', True)  # pose_imitation starts a video file afterwards
        if not any(self.read_state() for _ in range(5)):
            raise IOError("cannot read all 16 servos (tools/dxl_scan.py shows which are missing)")
        present = self.measured()
        for n in self.names:
            self._retry(self.packet.write2ByteTxRx, self.ids[n], ADDR_MOVING_SPEED, 0)  # we rate limit ourselves
        self.write_goals(present)  # torque on must not make anything jump
        self.torque(True)
        rospy.loginfo("real_robot_bridge: torque on, moving to the start pose in %.1f s", self.startup_time)
        up = StandUp(self.measured() or present, self.start_pose, self.governor,
                     rise_time=self.startup_time)
        self.cmd, dt, last, k = dict(present), 1.0 / self.rate, time.monotonic(), 0
        while up.state not in (up.DONE, up.FAILED) and not rospy.is_shutdown():
            t0 = time.monotonic()
            step, last, k = min(t0 - last, 0.1), t0, k + 1
            self.cmd = up.step(self.measured(), step)
            self.send(step)
            if k % 2 == 0:
                self.poll()
            time.sleep(max(0.0, dt - (time.monotonic() - t0)))
        if up.state == up.FAILED:
            raise RuntimeError("knees cannot lift the robot at start: hold it, check the supply")
        self.knee_floor = bend(self.start_pose, 'l')  # the knees are never straighter than this
        self.cmd = dict(up.cmd)
        if self.smoother:
            self.smoother.reset(self.cmd)
        rospy.set_param('~starting', False)
        rospy.loginfo("real_robot_bridge: ready, following %s",
                      '/robotis_mini/whole_body_controller/command')

    def send(self, dt):
        self.write_goals(self.governor.compensate(self.cmd, self.measured(), dt)
                         if self.leg_sync else self.cmd)

    def poll(self):
        """Read and publish; stop when the servos have not answered for comm_timeout."""
        if self.read_state():
            self.publish_state()
        elif time.monotonic() - self.state_time > self.comm_timeout:
            raise RuntimeError(f"no complete servo reading for {self.comm_timeout} s "
                               "(power, 3-pin cable or a dropped servo)")

    def run(self):
        self.startup()
        period = 1.0 / self.rate
        next_tick = last_tick = time.monotonic()
        last_health = last_read = 0.0
        while not rospy.is_shutdown():
            now = time.monotonic()
            dt, last_tick = min(now - last_tick, 0.1), now  # a slow read must not slow the motion
            with self.lock:
                target = self.target
            if target is not None:
                target = keep_bent(target, self.knee_floor)
                if self.smoother:
                    target = self.smoother.update(target, dt)
                if self.leg_sync:
                    self.cmd = self.governor.advance(self.cmd, target, self.measured(), dt,
                                                     self.max_speed * dt)
                    if self.governor.event:
                        rospy.logwarn("real_robot_bridge: %s", self.governor.event)
                        self.governor.event = ''
                else:
                    step = self.max_speed * dt
                    for n in self.names:
                        self.cmd[n] += float(np.clip(target[n] - self.cmd[n], -step, step))
            self.send(dt)

            if now - last_read > 1.0 / self.read_rate:
                last_read = now
                self.poll()
            if now - last_health > 1.0:
                last_health = now
                volt, temp = self.check_health()
                rospy.loginfo_throttle(10, "real_robot_bridge: bus %.1f V, max servo temp %s C",
                                       volt or float('nan'), temp)

            next_tick += period
            sleep = next_tick - time.monotonic()
            if sleep > 0:
                time.sleep(sleep)
            else:
                next_tick = time.monotonic()

    def shutdown(self):
        rospy.set_param('~starting', False)
        failed = self.torque(False)
        self.port.closePort()
        if failed:
            rospy.logerr("real_robot_bridge: torque off NOT confirmed by %d servos: "
                         "UNPLUG THE POWER", len(failed))
        else:
            rospy.logwarn("real_robot_bridge: torque OFF")


def main():
    rospy.init_node('real_robot_bridge')
    bridge = RealRobotBridge()
    try:
        bridge.run()
    except Exception as e:  # noqa: BLE001 - any failure must end with torque off
        rospy.logerr("real_robot_bridge: %s", e)
    finally:
        bridge.shutdown()


if __name__ == '__main__':
    main()
