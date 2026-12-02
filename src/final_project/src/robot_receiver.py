#!/usr/bin/env python3
"""Runs on the robot (Orange Pi, Python 3.6, no ROS): joint goals over Wi-Fi -> 16 XL-320.

The PC (remote_bridge.py) sends joint goals over UDP; this program drives the servos
through the U2D2 plugged into the Orange Pi, and sends measured states back. Everything
that needs fast feedback or must survive a lost connection runs here: speed limits,
leg_governor.py (standing up follows the measured knees) and all protection.

    python3 robot_receiver.py [--calibration real_robot_calibration.yaml] [--startup-time 3]

Needs in the same folder: leg_governor.py, motion_smoother.py, stand_up.py,
mini_joints.py, imu_reader.py and real_robot_calibration.yaml.
Nothing moves until the PC connects. Then:
  checks    all 16 servos answer, none in overload. Any pose is accepted; standing up from
            a full fold is the hardest load (it has tripped the knees' overload protection)
  stand up  to the start pose; waits while the knees lag, gives up if they cannot lift
  follow    the PC's goals
  no packet for --link-timeout s: hold the pose (torque stays on); the PC is followed
            again when it comes back
  stop      Ctrl+C on either side: torque off. HOLD THE ROBOT FIRST
  fault     servo in overload / overheating protection, low voltage, too hot, servos not
            answering: torque off and exit
"""
import argparse
import json
import os
import signal
import socket
import sys
import time

import yaml
from dynamixel_sdk import (COMM_SUCCESS, GroupSyncRead, GroupSyncWrite, PacketHandler,
                           PortHandler)

from leg_governor import LegGovernor, keep_bent
from imu_reader import Bno055Raw
from imu_stabilizer import ImuRateStabilizer
from motion_smoother import MotionSmoother
from stand_up import StandUp
from mini_joints import JOINT_NAMES, START_POSES, limits_with_knee

BROADCAST_ID = 254
# XL-320 control table (Protocol 2.0)
ADDR_TORQUE_ENABLE = 24
ADDR_GOAL_POSITION = 30
ADDR_MOVING_SPEED = 32
STATE_START, STATE_LENGTH = 35, 16  # 35..50 in one read:
OFF_GOAL_TORQUE, OFF_POSITION, OFF_LOAD, OFF_VOLT, OFF_TEMP, OFF_ERROR = 0, 2, 6, 10, 11, 15
DEG = 57.29578


def clip(x, lo, hi):
    return max(lo, min(hi, x))


def median(values):
    return sorted(values)[len(values) // 2]


def log(*args):
    try:
        print(time.strftime('%H:%M:%S'), *args)
        sys.stdout.flush()
    except OSError:  # SSH window gone; torque off must still happen
        pass


class Fault(Exception):
    pass


class Servos:
    def __init__(self, cal):
        self.cal = cal
        self.names = [n for n in JOINT_NAMES if n in cal['joints']]
        self.ids = {n: cal['joints'][n]['id'] for n in self.names}
        self.port = PortHandler(str(cal['port']))
        self.packet = PacketHandler(cal['protocol'])
        if not self.port.openPort() or not self.port.setBaudRate(cal['baudrate']):
            raise Fault('cannot open %s (U2D2 plugged into the Orange Pi?)' % cal['port'])
        self.writer = GroupSyncWrite(self.port, self.packet, ADDR_GOAL_POSITION, 2)
        self.reader = GroupSyncRead(self.port, self.packet, STATE_START, STATE_LENGTH)
        for n in self.names:
            self.reader.addParam(self.ids[n])
        self.state, self.state_time = {}, 0.0

    def read(self):
        if self.reader.txRxPacket() != COMM_SUCCESS:
            return False
        state = {}
        for n in self.names:
            def get(off, size):
                return self.reader.getData(self.ids[n], STATE_START + off, size)
            j, load = self.cal['joints'][n], get(OFF_LOAD, 2)
            state[n] = dict(
                pos=(get(OFF_POSITION, 2) - j['center']) / (j['sign'] * self.cal['units_per_rad']),
                load=(load % 1024) / 10.23 * (-1 if load >= 1024 else 1) * j['sign'],
                volt=get(OFF_VOLT, 1) / 10.0, temp=get(OFF_TEMP, 1),
                error=get(OFF_ERROR, 1), goal_torque=get(OFF_GOAL_TORQUE, 2))
        self.state, self.state_time = state, time.monotonic()
        return True

    def measured(self, max_age=0.3):
        if not self.state or time.monotonic() - self.state_time > max_age:
            return None
        return {n: v['pos'] for n, v in self.state.items()}

    def tripped(self):
        """Servos that switched themselves off (they still answer). Overload (1) and overheating
        (2) shut an XL-320 down and zero its goal torque; the input voltage bit (4) only flags
        a voltage dip, so it is reported but does not count."""
        return ['%s (ID %d: error %d, goal torque %d, %.1f V, %d C, load %.0f%%)'
                % (n, self.ids[n], v['error'], v['goal_torque'], v['volt'], v['temp'], v['load'])
                for n, v in self.state.items() if v['error'] & 3 or v['goal_torque'] == 0]

    def voltage_flags(self):
        return [self.ids[n] for n, v in self.state.items() if v['error'] & 4]

    def write(self, angles):
        self.writer.clearParam()
        for n in self.names:
            j = self.cal['joints'][n]
            t = int(clip(round(j['center'] + j['sign'] * angles[n] * self.cal['units_per_rad']),
                         0, 1023))
            self.writer.addParam(self.ids[n], [t & 0xFF, (t >> 8) & 0xFF])
        self.writer.txPacket()

    def _confirm(self, write, n, addr, value):
        for _ in range(3):
            if write(self.port, self.ids[n], addr, value)[0] == COMM_SUCCESS:
                return True
            time.sleep(0.005)
        return False

    def torque_on(self):
        for n in self.names:  # speed 0 = unlimited: the goals themselves are rate limited
            if not (self._confirm(self.packet.write2ByteTxRx, n, ADDR_MOVING_SPEED, 0)
                    and self._confirm(self.packet.write1ByteTxRx, n, ADDR_TORQUE_ENABLE, 1)):
                raise Fault('servo ID %d does not answer' % self.ids[n])

    def torque_off(self):
        """Broadcast first (reaches servos that no longer answer), then confirm each."""
        try:
            for _ in range(3):
                self.packet.write1ByteTxOnly(self.port, BROADCAST_ID, ADDR_TORQUE_ENABLE, 0)
                time.sleep(0.005)
            failed = [self.ids[n] for n in self.names
                      if not self._confirm(self.packet.write1ByteTxRx, n, ADDR_TORQUE_ENABLE, 0)]
        except Exception as e:  # e.g. the U2D2 was unplugged
            failed = str(e)
        if failed:
            log('!!! torque off NOT confirmed (%s): UNPLUG THE POWER' % failed)
        else:
            log('torque OFF')


class Link:
    """UDP from one PC at a time: the first session seen, until it stops or goes away."""

    def __init__(self, port, key):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(('', port))
        self.sock.setblocking(False)
        self.key, self.peer, self.session = key, None, None
        self.seq, self.last, self.goal, self.stop = -1, 0.0, None, False

    def release(self):
        self.peer = self.session = self.goal = None
        self.seq, self.stop = -1, False

    def poll(self):
        while True:
            try:
                data, addr = self.sock.recvfrom(4096)
            except (BlockingIOError, ConnectionError):
                return
            try:
                m = json.loads(data.decode())
                if m['key'] != self.key:
                    continue
                session, seq, goal = m['session'], int(m['seq']), m.get('q')
                goal = goal and {n: float(v) for n, v in goal.items()}
            except (ValueError, KeyError, TypeError, AttributeError):
                continue
            # A new PC program may take over from one that went away without stopping
            if not m.get('stop') and (self.session is None or (
                    session != self.session and time.monotonic() - self.last > 2.0)):
                self.goal, self.stop = None, False
                self.session, self.seq = session, -1
                log('PC connected from %s' % addr[0])
            if session != self.session or seq <= self.seq:
                continue
            self.seq, self.peer, self.last = seq, addr, time.monotonic()
            self.stop = self.stop or bool(m.get('stop'))
            if goal and set(goal) == set(JOINT_NAMES) and all(abs(v) < 10 for v in goal.values()):
                self.goal = goal  # (NaN fails the comparison)

    def send(self, message):
        if self.peer:
            try:
                self.sock.sendto(json.dumps(message).encode(), self.peer)
            except OSError:
                pass


class Receiver:
    def __init__(self, args):
        with open(args.calibration) as f:
            cal = yaml.safe_load(f)
        self.args = args
        self.servos = Servos(cal)
        self.imu = None
        self.imu_state = None
        if args.imu:
            try:
                self.imu = Bno055Raw(args.imu_bus, args.imu_addr)
                log('IMU raw telemetry enabled (no calibration/offset writes, no zeroing)')
            except OSError as e:
                self.servos.port.closePort()
                raise Fault('cannot start BNO055: %s' % e)
        try:
            self.link = Link(args.port, args.key)
        except OSError as e:
            if self.imu:
                self.imu.close()
            self.servos.port.closePort()
            raise Fault('cannot bind UDP port %d: %s' % (args.port, e))
        self.limits = limits_with_knee(args.max_knee)
        self.status, self.low, self.hot, self.trips = 'waiting', 0, 0, 0
        self.flags, self.next_flags = set(), 0.0
        self.next_imu_error = 0.0
        self.next_read = self.next_send = self.next_health = 0.0
        self.sent = []  # last goals written, JOINT_NAMES order (logged on the PC)

    # ---------- shared by stand-up and following ----------
    def service(self):
        """Link, servo reading, protection and status reply; call once per control step."""
        self.link.poll()
        now = time.monotonic()
        if now >= self.next_read:
            self.next_read = now + 1.0 / self.args.read_rate
            if not self.servos.read() and now - self.servos.state_time > 1.0:
                raise Fault('servos have not answered completely for 1 s (power or 3-pin cable)')
            bad = self.servos.tripped()
            self.trips = self.trips + 1 if bad else 0  # one corrupted reading is not a fault
            if self.trips >= 3:
                raise Fault('servo protection: ' + ', '.join(bad))
            flags = self.servos.voltage_flags()
            self.flags.update(flags)
            if self.flags and now >= self.next_flags:  # at most every 2 s
                self.next_flags = now + 2.0
                low = min(self.servos.state.values(), key=lambda v: v['volt'])
                log('voltage dipped too low on ID %s (lowest now %.1f V)'
                    % (sorted(self.flags), low['volt']))
                self.flags = set()
        if now >= self.next_health:
            self.next_health = now + 1.0
            self.health()
        if now >= self.next_send:
            self.next_send = now + 0.04
            self.report()

    def health(self):
        volt = median([v['volt'] for v in self.servos.state.values()])
        temp = max(v['temp'] for v in self.servos.state.values())
        self.low = self.low + 1 if volt < self.args.min_voltage else 0
        self.hot = self.hot + 1 if temp > 65 else 0
        if self.low:
            log('bus voltage %.1f V (low %d/3)' % (volt, self.low))
        if self.low >= 3:
            raise Fault('bus voltage %.1f V < %.1f V for 3 s' % (volt, self.args.min_voltage))
        if self.hot >= 3:
            raise Fault('servo at %d C' % temp)

    def report(self):
        s = self.servos.state
        message = dict(status=self.status, sent=self.sent, state={
            n: [round(v['pos'], 4), round(v['load'], 1), v['volt'], v['temp']]
            for n, v in s.items()})
        if self.imu is not None:
            if self.imu_state is None:
                self.sample_imu()
            if self.imu_state is not None:
                message['imu'] = self.imu_state
        self.link.send(message)

    def sample_imu(self):
        if self.imu is None:
            return None
        try:
            self.imu_state = self.imu.sample()
        except OSError as e:
            now = time.monotonic()
            if now >= self.next_imu_error:
                self.next_imu_error = now + 2.0
                log('IMU read failed:', e)
            self.imu_state = None
        return self.imu_state

    # ---------- session ----------
    def run(self):
        log('waiting for the PC on UDP port %d (torque is off)' % self.args.port)
        while True:
            self.link.poll()
            if self.link.session is not None and not self.link.stop:
                self.session()
                log('waiting for the PC')
            else:
                if self.link.stop:
                    self.link.release()
                time.sleep(0.02)

    def session(self):
        self.status, self.low, self.hot, self.trips = 'checking', 0, 0, 0
        try:
            self.check()
        except Fault as e:
            log('not starting:', e)
            self.status = 'refused: %s' % e
            # Stay refused until this PC program ends
            while not self.link.stop and time.monotonic() - self.link.last < 1.0:
                self.link.poll()
                self.report()
                time.sleep(0.1)
            self.status = 'waiting'
            self.link.release()
            return
        try:
            self.follow()
            log('stopped by the PC')
        except Fault as e:
            self.status = 'fault: %s' % e
            log('FAULT:', e)
            for _ in range(5):
                self.report()
                time.sleep(0.02)
            raise
        finally:
            self.servos.torque_off()
        self.status = 'waiting'
        self.link.release()

    def check(self):
        if not any(self.servos.read() for _ in range(10)):
            raise Fault('not all 16 servos answer')
        for _ in range(5):  # all of several readings
            bad = self.servos.tripped()
            if not bad:
                return
            self.servos.read()
        raise Fault('in protection, power cycle the robot: ' + ', '.join(bad))

    def follow(self):
        servos, args = self.servos, self.args
        present = servos.measured()
        if present is None:
            raise Fault('no recent servo reading')
        servos.write(present)  # torque on must not make anything jump
        servos.torque_on()
        log('torque on, standing up in %.1f s' % args.startup_time)
        self.status = 'starting'
        start = START_POSES[args.start_pose]
        gov = LegGovernor(self.limits, max_rise_speed=args.max_rise_speed)
        stabilizer = ImuRateStabilizer(
            self.limits,
            pitch_axis=args.imu_pitch_axis, pitch_sign=args.imu_pitch_sign,
            roll_axis=args.imu_roll_axis, roll_sign=args.imu_roll_sign,
            pitch_kd=args.imu_pitch_kd, roll_kd=args.imu_roll_kd,
            cutoff=args.imu_cutoff, deadband_rate=args.imu_deadband,
            max_pitch=args.imu_max_pitch / DEG, max_roll=args.imu_max_roll / DEG,
            correction_speed=args.imu_correction_speed / DEG,
            ramp_time=args.imu_ramp_time)
        if stabilizer.configured:
            log('IMU stabilizer configured; correction begins after stand-up')
        smoother = MotionSmoother(args.smooth_omega) if args.smooth_omega > 0 else None
        up = StandUp(present, start, gov, rise_time=args.startup_time)
        cmd, stalls, hold = dict(present), 0, False
        period, last = 1.0 / args.rate, time.monotonic()
        link_lost = False
        while not self.link.stop:
            t0 = time.monotonic()
            dt, last = min(t0 - last, 0.1), t0
            imu_state = self.sample_imu()
            measured = servos.measured()
            quiet = t0 - self.link.last > args.link_timeout
            if quiet != link_lost:
                link_lost = quiet
                log('no packets from the PC: holding' if quiet else 'PC is back')
            if hold or quiet:
                pass
            elif up.state not in (up.DONE, up.FAILED):
                cmd = up.step(measured, dt)
                if up.state == up.FAILED:
                    hold = True
                    log('knees cannot lift the robot: holding here, stop the PC program')
                elif up.state == up.DONE:
                    self.status = 'following'
                    self.link.goal = None  # only goals sent from now on
                    if smoother:
                        smoother.reset(cmd)
                    log('ready, following the PC')
            elif self.link.goal:
                target = {n: clip(self.link.goal[n], *self.limits[n]) for n in cmd}
                target = keep_bent(target, args.min_knee / DEG)
                if smoother:
                    target = smoother.update(target, dt)
                cmd = gov.advance(cmd, target, measured, dt, args.max_speed * dt)
                if gov.event:
                    stalls += 1
                    log(gov.event)
                    gov.event = ''
                    if stalls >= 2:
                        hold = True
                        log('second time: holding here, stop the PC program')
            if hold:
                self.status = 'stalled'
            sent = gov.compensate(cmd, measured, dt) if not hold else cmd
            gyro = imu_state.get('gyro') if imu_state else None
            active = up.state == up.DONE and not hold
            sent = stabilizer.update(sent, cmd, gyro, dt, active)
            if imu_state is not None:
                imu_state['stabilizer'] = [
                    stabilizer.info.get(k, 0.0) for k in (
                        'measured_roll', 'measured_pitch', 'desired_roll', 'desired_pitch',
                        'correction_roll', 'correction_pitch')]
            servos.write(sent)
            self.sent = [round(sent[n], 3) for n in JOINT_NAMES]
            self.service()
            time.sleep(max(0.0, period - (time.monotonic() - t0)))


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    ap = argparse.ArgumentParser()
    ap.add_argument('--calibration', default=os.path.join(here, 'real_robot_calibration.yaml'))
    ap.add_argument('--port', type=int, default=5700)
    ap.add_argument('--key', default='mini', help='must match the PC; keeps stray packets out')
    ap.add_argument('--start-pose', choices=sorted(START_POSES), default='stand')
    ap.add_argument('--startup-time', type=float, default=3.0)
    ap.add_argument('--min-knee', type=float, default=30.0,
                    help='deg, the knees are never straighter than this')
    ap.add_argument('--max-knee', type=float, default=2.25, help='rad')
    ap.add_argument('--max-speed', type=float, default=2.0, help='rad/s per joint')
    ap.add_argument('--max-rise-speed', type=float, default=0.6, help='rad/s, knees')
    ap.add_argument('--smooth-omega', type=float, default=25.0,
                    help='rad/s, continuous motion between camera frames (0 = off)')
    ap.add_argument('--min-voltage', type=float, default=6.3)
    ap.add_argument('--link-timeout', type=float, default=0.5)
    ap.add_argument('--rate', type=float, default=50.0)
    ap.add_argument('--read-rate', type=float, default=25.0)
    ap.add_argument('--imu', action='store_true', help='send raw BNO055 telemetry to the PC')
    ap.add_argument('--imu-bus', type=int, default=1)
    ap.add_argument('--imu-addr', type=lambda s: int(s, 0), default=0x28)
    ap.add_argument('--imu-pitch-axis', choices='xyz', default='x')
    ap.add_argument('--imu-pitch-sign', type=float, choices=(-1.0, 1.0), default=1.0)
    ap.add_argument('--imu-roll-axis', choices='xyz', default='y')
    ap.add_argument('--imu-roll-sign', type=float, choices=(-1.0, 1.0), default=1.0)
    ap.add_argument('--imu-pitch-kd', type=float, default=0.0, help='s; 0 disables pitch correction')
    ap.add_argument('--imu-roll-kd', type=float, default=0.0, help='s; 0 disables roll correction')
    ap.add_argument('--imu-cutoff', type=float, default=5.0, help='gyro low-pass cutoff, Hz')
    ap.add_argument('--imu-deadband', type=float, default=0.02, help='rate error deadband, rad/s')
    ap.add_argument('--imu-max-pitch', type=float, default=2.0, help='maximum ankle correction, deg')
    ap.add_argument('--imu-max-roll', type=float, default=1.0, help='maximum hip correction, deg')
    ap.add_argument('--imu-correction-speed', type=float, default=15.0, help='deg/s')
    ap.add_argument('--imu-ramp-time', type=float, default=1.0, help='seconds')
    receiver = None

    def interrupt(*_):  # closing the SSH window must turn torque off like Ctrl+C
        raise KeyboardInterrupt
    for sig in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, interrupt)
    try:
        receiver = Receiver(ap.parse_args())
        receiver.run()
    except KeyboardInterrupt:
        log('Ctrl+C')
    except Fault as e:
        log('exit:', e)
    finally:
        if receiver:
            if receiver.imu:
                receiver.imu.close()
            receiver.servos.port.closePort()


if __name__ == '__main__':
    main()
