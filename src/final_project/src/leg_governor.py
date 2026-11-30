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

Pure logic (no ROS, no servo I/O).
"""
import numpy as np

LEG_JOINTS = {s: [f'{s}_{j}_joint' for j in ('hip', 'thigh', 'knee', 'ankle', 'foot')]
              for s in 'lr'}
ALL_LEGS = LEG_JOINTS['l'] + LEG_JOINTS['r']


def bend(q, s):
    """Knee flexion of leg s (rad, positive = bent)."""
    return q[f'{s}_knee_joint'] * (1.0 if s == 'r' else -1.0)


class LegGovernor:
    def __init__(self, limits, max_rise_speed=0.7, max_lead=0.8, deadband=0.07,
                 thigh_share=0.782 / 2.244, comp_speed=4.0, stall_time=1.5, stall_hold=3.0):
        self.limits = limits
        self.max_rise_speed = max_rise_speed  # rad/s, knees
        self.max_lead = max_lead              # rad, measured minus commanded knee bend
        self.deadband = deadband              # rad, normal droop under load (3 deg standing)
        self.thigh_share = thigh_share        # thigh / knee flexion along the squat path
        self.comp_speed = comp_speed          # rad/s, how fast the correction may change
        self.stall_time, self.stall_hold = stall_time, stall_hold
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
        if not rising:
            for n in ALL_LEGS:
                new[n] = cmd[n] + float(np.clip(target[n] - cmd[n], -max_step, max_step))
        else:
            delta = {n: target[n] - cmd[n] for n in ALL_LEGS}
            worst = max(abs(d) for d in delta.values())
            knee = max(abs(delta[f'{s}_knee_joint']) for s in 'lr')
            k = min(1.0, max_step / worst, self.max_rise_speed * dt / knee)
            # Slow down over the second half of the allowed lead, stop at max_lead
            k *= float(np.clip((self.max_lead - lead) / (0.5 * self.max_lead), 0.0, 1.0))
            for n in ALL_LEGS:
                new[n] = cmd[n] + k * delta[n]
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
        return cmd

    def compensate(self, cmd, measured, dt):
        """Goals to send: cmd with thighs and ankles matched to the measured knees."""
        for s in 'lr':
            if measured is not None:
                want = max(0.0, bend(measured, s) - bend(cmd, s) - self.deadband)
                self.comp[s] += float(np.clip(want - self.comp[s], -self.comp_speed * dt,
                                              self.comp_speed * dt))
        return self._apply(cmd)

    def _apply(self, cmd):
        out = dict(cmd)
        for s in 'lr':
            sign = -1.0 if s == 'r' else 1.0
            for j, d in (('thigh', sign * self.thigh_share),
                         ('ankle', -sign * (1.0 - self.thigh_share))):
                n = f'{s}_{j}_joint'
                out[n] = float(np.clip(cmd[n] + d * self.comp[s], *self.limits[n]))
        return out
