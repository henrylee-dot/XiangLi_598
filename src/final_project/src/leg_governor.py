"""Keeps the legs coordinated on the real robot while it stands up from a squat.

Each XL-320 follows its own goal, and on the way up the knees carry the load: in a
recorded run they lagged up to 47 deg while thighs and ankles arrived on time. The
soles then tilt against the torso (38 deg) and the robot tips backwards.

A. Rise speed: while both knees extend, all leg joints move together, with the knees
   at most max_rise_speed.
B. Follow the measured knee: where a knee is more bent than commanded, that leg's thigh
   and ankle goals move along the squat path to match the *measured* knee, so the sole
   stays parallel to the torso. The knee goal itself keeps leading (an XL-320 pushes in
   proportion to its error, so holding the goal back would leave it without torque), up
   to max_lead; then the whole rise waits. A rise that makes no progress for stall_time
   is given up: the legs hold where they are for stall_hold seconds, then try again.

C. No snapping up: a saturated knee stores its whole lead and springs open once it can
   move (96 -> 65 deg in 0.3 s in simulation); the ankles cannot follow and the robot
   tips forwards. The faster a knee extends beyond max_rise_speed, the less it may lead.
D. Torso level: the measured angle between torso and sole (thigh + knee - ankle) is driven
   to the commanded one with a slow correction on the thighs. Two-legged squats command
   0 (torso perpendicular to the sole); a lean commanded for standing on one leg is kept.
   Joint angles only: tipping over the edge of the foot is not seen (that needs the IMU).

Pure logic (no ROS, no servo I/O).
"""
import numpy as np

from mini_joints import squat_thigh

LEG_JOINTS = {s: [f'{s}_{j}_joint' for j in ('hip', 'thigh', 'knee', 'ankle', 'foot')]
              for s in 'lr'}
ALL_LEGS = LEG_JOINTS['l'] + LEG_JOINTS['r']
ROLL_JOINTS = [f'{s}_{j}_joint' for s in 'lr' for j in ('hip', 'foot')]


def bend(q, s):
    """Knee flexion of leg s (rad, positive = bent)."""
    return q[f'{s}_knee_joint'] * (1.0 if s == 'r' else -1.0)


def pitch(q, s):
    """Torso pitch relative to the sole of leg s (rad, positive = leaning forward)."""
    sign = -1.0 if s == 'r' else 1.0
    return sign * (q[f'{s}_thigh_joint'] + q[f'{s}_knee_joint'] - q[f'{s}_ankle_joint'])


def keep_bent(q, floor):
    """q with no knee straighter than floor (rad of bend): the missing bend is added along the
    squat path, so the torso angle does not change."""
    out = dict(q)
    for s in 'lr':
        sign, b = (-1.0 if s == 'r' else 1.0), bend(q, s)
        if b >= floor:
            continue
        thigh = squat_thigh(floor) - squat_thigh(max(0.0, b))
        out[f'{s}_knee_joint'] -= sign * (floor - b)
        out[f'{s}_thigh_joint'] += sign * thigh
        out[f'{s}_ankle_joint'] -= sign * ((floor - b) - thigh)
    return out


class LegGovernor:
    def __init__(self, limits, max_rise_speed=0.6, max_lead=0.8, deadband=0.07,
                 comp_speed=4.0, stall_time=1.5, stall_hold=3.0,
                 snap_gain=2.0, snap_floor=0.1, snap_attack=1e3, snap_release=1e3, slow_from=0.5,
                  level_rate=2.0, level_rate_rise=1.5, level_max=0.2, level_max_rise=0.1):
        self.limits = limits
        # rad/s, knees. Slower rising wobbles less but loads the knees and the supply longer
        self.max_rise_speed = max_rise_speed
        self.max_lead = max_lead              # rad, measured minus commanded knee bend
        self.deadband = deadband              # rad, normal droop under load (3 deg standing)
        self.comp_speed = comp_speed          # rad/s, how fast the correction may change
        self.stall_time, self.stall_hold = stall_time, stall_hold
        self.snap_gain = snap_gain            # lead given up per (speed / max_rise_speed - 1)
        # Never below this share of max_lead: a servo pushes in proportion to its error, and a
        # knee left with little error has no strength to lift the robot (seen on the robot)
        self.snap_floor = snap_floor
        self.slow_from = slow_from            # share of max_lead where the rise slows down
        self.snap_attack, self.snap_release = snap_attack, snap_release  # 1/s
        self.ease = {'l': 1.0, 'r': 1.0}      # share of max_lead allowed now
        self.level_rate = level_rate          # 1/s, torso level correction
        # rad. On the robot the thighs sag: 0.1 was used up standing and the torso still leaned
        # back 5 deg. While standing up the torso swings forward, so less there
        self.level_max_rise = level_max_rise
        self.level_rate_rise = level_rate_rise  # 1/s, the same while standing up
        self.rising = False
        self.level_max = level_max            # rad
        self.level = {'l': 0.0, 'r': 0.0}
        self.history = {'l': [], 'r': []}     # (time, knee bend) of the last 0.12 s
        self.clock = 0.0
        self.comp = {'l': 0.0, 'r': 0.0}
        self.stall_ref, self.stalled_for, self.hold_left = None, 0.0, 0.0
        self.event = ''                       # set when a stall is detected, for logging

    def advance(self, cmd, target, measured, dt, max_step):
        """Next cmd for all joints. measured: joint dict, or None when feedback is stale
        (the legs then wait; driving them blind is what tipped the robot)."""
        new = dict(cmd)
        for n in cmd:
            if n not in ALL_LEGS:
                new[n] = cmd[n] + float(np.clip(target[n] - cmd[n], -max_step, max_step))
        if measured is None:
            return new
        if self.hold_left > 0:
            self.hold_left -= dt
            return new
        rising = all(bend(target, s) < bend(cmd, s) - 0.02 and bend(cmd, s) > 0.35 for s in 'lr')
        lead = max(bend(measured, s) - bend(cmd, s) for s in 'lr')
        # Still catching up counts; a standing robot's knees droop 9 to 13 deg and do not
        self.rising = rising or lead > 0.3
        if not rising:
            for n in ALL_LEGS:
                new[n] = cmd[n] + float(np.clip(target[n] - cmd[n], -max_step, max_step))
        else:
            delta = {n: target[n] - cmd[n] for n in ALL_LEGS}
            worst = max(abs(d) for n, d in delta.items() if n not in ROLL_JOINTS)
            knee = max(abs(delta[f'{s}_knee_joint']) for s in 'lr')
            k = min(1.0, max_step / worst, self.max_rise_speed * dt / knee)
            # Slow down near the allowed lead, stop at max_lead
            k *= float(np.clip((self.max_lead - lead) / ((1.0 - self.slow_from) * self.max_lead),
                               0.0, 1.0))
            for n in ALL_LEGS:  # hip and foot roll (weight shift) are not slowed down
                new[n] = cmd[n] + (float(np.clip(delta[n], -max_step, max_step))
                                   if n in ROLL_JOINTS else k * delta[n])
        return self._check_stall(new, measured, lead, dt)

    def _check_stall(self, cmd, measured, lead, dt):
        height = max(bend(measured, s) for s in 'lr')
        if lead < 0.6 * self.max_lead or self.stall_ref is None or height < self.stall_ref - 0.05:
            self.stall_ref, self.stalled_for = height, 0.0
            return cmd
        self.stalled_for += dt
        if self.stalled_for < self.stall_time:
            return cmd
        self.event = 'knees cannot lift the robot (lead %.0f deg): holding' % np.degrees(lead)
        self.stall_ref, self.stalled_for, self.hold_left = None, 0.0, self.stall_hold
        cmd = self._apply(cmd)  # give up the lead: hold the pose the knees actually reached
        for s in 'lr':
            cmd[f'{s}_knee_joint'] = float(np.clip(measured[f'{s}_knee_joint'],
                                                   *self.limits[f'{s}_knee_joint']))
            self.comp[s] = 0.0
            self.level[s] = 0.0
        return cmd

    def compensate(self, cmd, measured, dt):
        """Goals to send: cmd with thighs and ankles matched to the measured knees, the torso
        kept level and the knees kept from snapping open."""
        self.clock += dt
        for s in 'lr':
            if measured is None:
                self.history[s] = []
                continue
            want = max(0.0, bend(measured, s) - bend(cmd, s) - self.deadband)
            self.comp[s] += float(np.clip(want - self.comp[s], -self.comp_speed * dt,
                                          self.comp_speed * dt))
            # Torso against sole: positive = torso leans further forward than commanded
            error = pitch(measured, s) - pitch(cmd, s)
            rate = self.level_rate_rise if self.rising else self.level_rate
            limit = self.level_max_rise if self.rising else self.level_max
            level = float(np.clip(self.level[s] + rate * error * dt, -self.level_max, self.level_max))
            if abs(level) > limit:  # bring it back without a jump
                level = float(np.sign(level)) * max(limit, abs(self.level[s]) - 0.3 * dt)
            self.level[s] = level
            h = self.history[s]
            h.append((self.clock, bend(measured, s)))
            while len(h) > 2 and h[1][0] < self.clock - 0.12:
                h.pop(0)
        out = self._apply(cmd)
        for s in 'lr':
            h, want = self.history[s], 1.0
            if len(h) >= 2 and h[-1][0] - h[0][0] >= 0.05:
                speed = (h[0][1] - h[-1][1]) / (h[-1][0] - h[0][0])  # extending
                want = float(np.clip(1.0 - self.snap_gain * (speed / self.max_rise_speed - 1.0),
                                     self.snap_floor, 1.0))
            # Given up quickly, given back a little slower
            self.ease[s] += float(np.clip(want - self.ease[s], -self.snap_attack * dt,
                                          self.snap_release * dt))
            if measured is None or self.ease[s] >= 1.0:
                continue
            knee = bend(measured, s)
            if knee - bend(out, s) > self.ease[s] * self.max_lead:
                n = '%s_knee_joint' % s
                out[n] = float(np.clip((knee - self.ease[s] * self.max_lead)
                                       * (1 if s == 'r' else -1), *self.limits[n]))
        return out

    def _apply(self, cmd):
        out = dict(cmd)
        for s in 'lr':
            sign = -1.0 if s == 'r' else 1.0
            knee = max(0.0, bend(cmd, s))
            thigh = squat_thigh(knee + self.comp[s]) - squat_thigh(knee)  # along the squat path
            for j, d in (('thigh', sign * (thigh - self.level[s])),
                         ('ankle', -sign * (self.comp[s] - thigh))):
                n = f'{s}_{j}_joint'
                out[n] = float(np.clip(cmd[n] + d, *self.limits[n]))
        return out
