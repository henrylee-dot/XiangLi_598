"""Standing up at start, from whatever pose the robot was put down in.

A robot put down folded usually leans back (torso 16 to 48 deg behind the soles). Moving
every joint straight to the standing pose kept that lean on the way up. Instead:
1. align: knees stay as they are, thighs and ankles go to the squat path, so the torso gets
   level while the robot still sits on its folded legs; arms go to the start pose
2. rise: the same governed rise as after a normal squat, with full push and patience: a knee
   that stands still for a second may still get up (it did on the robot)

Pure Python (also runs on the robot's Orange Pi).
"""
from leg_governor import LEG_JOINTS, bend
from mini_joints import squat_thigh


class StandUp:
    ALIGN, RISE, DONE, FAILED = 'align', 'rise', 'done', 'failed'

    def __init__(self, present, start, governor, rise_time=3.0, align_time=1.2, timeout=12.0):
        self.present, self.start, self.gov = dict(present), dict(start), governor
        self.align_time, self.timeout = align_time, timeout
        self.t, self.state, self.cmd = 0.0, self.ALIGN, dict(present)
        self.best, self.still = None, 0.0   # straightest knee so far, s without progress
        self.tolerance = 0.35               # rad of knee droop that still counts as standing
        self.patience = 3.0                 # s without any progress before giving up
        self.stall_time, governor.stall_time = governor.stall_time, 1e9  # patience decides here
        knee = max(0.0, 0.5 * (bend(present, 'l') + bend(present, 'r')))
        self.speed = governor.max_rise_speed
        self.rise_speed = max(0.2, (knee - bend(start, 'l')) / max(rise_time, 0.5))
        thigh = squat_thigh(knee)
        ankle = min(1.55, knee - thigh)
        self.aligned = dict(start)  # arms as in the start pose
        for s, sign in (('l', 1.0), ('r', -1.0)):
            hip, th, kn, an, foot = LEG_JOINTS[s]
            self.aligned.update({hip: 0.0, th: sign * thigh, kn: -sign * knee,
                                 an: -sign * ankle, foot: 0.0})

    def step(self, measured, dt):
        """Next joint goals before LegGovernor.compensate()."""
        self.t += dt
        if self.state == self.ALIGN:
            a = min(1.0, self.t / self.align_time)
            a = a * a * (3.0 - 2.0 * a)
            self.cmd = {n: self.present[n] + a * (self.aligned[n] - self.present[n])
                        for n in self.present}
            if self.t >= self.align_time:
                self.state = self.RISE
                self.gov.max_rise_speed = self.rise_speed
        elif self.state == self.RISE:
            self.cmd = self.gov.advance(self.cmd, self.start, measured, dt, 1.0 * dt)
            if measured is None:
                return self.cmd
            knee = max(bend(measured, s) for s in 'lr')
            if self.best is None or knee < self.best - 0.03:
                self.best, self.still = knee, 0.0
            else:
                self.still += dt
            near = knee - bend(self.start, 'l') < self.tolerance
            sent = all(abs(self.cmd[n] - self.start[n]) < 0.02 for n in self.start)
            if near and (sent or self.still > 1.0):
                # Standing. A few degrees of droop are not worth more force
                self.cmd = dict(self.start)
                self._finish(self.DONE)
            elif self.still > self.patience or self.t > self.timeout:
                self._finish(self.FAILED)
                self.cmd = dict(measured)  # no error left, so the servos stop pushing
        return self.cmd

    def _finish(self, state):
        self.state, self.gov.max_rise_speed, self.gov.event = state, self.speed, ''
        self.gov.stall_time = self.stall_time
