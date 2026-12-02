#!/usr/bin/env python3
"""Small local IMU rate-feedback correction for the real ROBOTIS MINI.

The camera/CoM pipeline still determines the motion.  This controller only
adds a bounded correction to the final leg goals so measured torso angular
velocity follows the angular velocity implied by the planned pose.  It uses a
fixed sensor-axis mapping and never tares, zeros, or integrates the IMU.
"""
import math


AXES = {'x': 0, 'y': 1, 'z': 2}


def clip(value, limit):
    return max(-limit, min(limit, value))


def deadband(value, width):
    if abs(value) <= width:
        return 0.0
    return value - math.copysign(width, value)


def torso_pitch(q):
    """Mean torso pitch relative to the soles, positive forward."""
    values = []
    for side, sign in (('l', 1.0), ('r', -1.0)):
        values.append(sign * (q['%s_thigh_joint' % side]
                              + q['%s_knee_joint' % side]
                              - q['%s_ankle_joint' % side]))
    return 0.5 * sum(values)


def torso_roll(q):
    """Mean planned torso roll relative to the soles in joint coordinates."""
    return 0.5 * sum(q['%s_hip_joint' % side] - q['%s_foot_joint' % side]
                     for side in 'lr')


class ImuRateStabilizer:
    def __init__(self, limits, pitch_axis='x', pitch_sign=1.0,
                 roll_axis='y', roll_sign=1.0, pitch_kd=0.0, roll_kd=0.0,
                 cutoff=5.0, deadband_rate=0.02, max_pitch=math.radians(2.0),
                 max_roll=math.radians(1.0), correction_speed=math.radians(15.0),
                 ramp_time=1.0, max_desired_rate=1.0):
        self.limits = limits
        self.pitch_axis, self.pitch_sign = AXES[pitch_axis], pitch_sign
        self.roll_axis, self.roll_sign = AXES[roll_axis], roll_sign
        self.pitch_kd, self.roll_kd = pitch_kd, roll_kd
        self.cutoff, self.deadband_rate = cutoff, deadband_rate
        self.max_pitch, self.max_roll = max_pitch, max_roll
        self.correction_speed = correction_speed
        self.ramp_time, self.max_desired_rate = ramp_time, max_desired_rate
        self.filtered = {'pitch': 0.0, 'roll': 0.0}
        self.correction = {'pitch': 0.0, 'roll': 0.0}
        self.previous_pose = None
        self.ramp = 0.0
        self.info = {}

    @property
    def configured(self):
        return self.pitch_kd > 0.0 or self.roll_kd > 0.0

    def reset(self):
        self.filtered = {'pitch': 0.0, 'roll': 0.0}
        self.correction = {'pitch': 0.0, 'roll': 0.0}
        self.previous_pose = None
        self.ramp = 0.0
        self.info = {}

    def update(self, output, planned, gyro, dt, enabled):
        """Return output plus bounded IMU correction; gyro is sensor-frame rad/s."""
        dt = max(1e-4, min(dt, 0.1))
        pose = {'pitch': torso_pitch(planned), 'roll': torso_roll(planned)}
        desired = {'pitch': 0.0, 'roll': 0.0}
        if self.previous_pose is not None:
            for axis in desired:
                desired[axis] = clip((pose[axis] - self.previous_pose[axis]) / dt,
                                     self.max_desired_rate)
        self.previous_pose = pose

        measured = {'pitch': 0.0, 'roll': 0.0}
        valid = gyro is not None and len(gyro) == 3
        if valid:
            measured['pitch'] = self.pitch_sign * gyro[self.pitch_axis]
            measured['roll'] = self.roll_sign * gyro[self.roll_axis]
            alpha = 1.0 - math.exp(-2.0 * math.pi * self.cutoff * dt)
            for axis in measured:
                self.filtered[axis] += alpha * (measured[axis] - self.filtered[axis])

        active = enabled and valid and self.configured
        ramp_step = dt / self.ramp_time if self.ramp_time > 0 else 1.0
        self.ramp = max(0.0, min(1.0, self.ramp + (ramp_step if active else -ramp_step)))
        gains = {'pitch': self.pitch_kd, 'roll': self.roll_kd}
        limits = {'pitch': self.max_pitch, 'roll': self.max_roll}
        for axis in self.correction:
            error = deadband(desired[axis] - self.filtered[axis], self.deadband_rate)
            want = self.ramp * clip(gains[axis] * error, limits[axis]) if active else 0.0
            step = self.correction_speed * dt
            self.correction[axis] += clip(want - self.correction[axis], step)

        out = dict(output)
        pitch_correction = self.correction['pitch']
        # Same physical ankle pitch uses opposite mathematical signs on left/right.
        out['l_ankle_joint'] = self._joint('l_ankle_joint', out['l_ankle_joint']
                                           - pitch_correction)
        out['r_ankle_joint'] = self._joint('r_ankle_joint', out['r_ankle_joint']
                                           + pitch_correction)
        # Roll axes share the same convention.  Use the hips for the first, small correction.
        roll_correction = self.correction['roll']
        for side in 'lr':
            name = '%s_hip_joint' % side
            out[name] = self._joint(name, out[name] + roll_correction)

        self.info = dict(active=active, ramp=self.ramp,
                         measured_roll=self.filtered['roll'],
                         measured_pitch=self.filtered['pitch'],
                         desired_roll=desired['roll'], desired_pitch=desired['pitch'],
                         correction_roll=roll_correction,
                         correction_pitch=pitch_correction)
        return out

    def _joint(self, name, value):
        lo, hi = self.limits[name]
        return max(lo, min(hi, value))
