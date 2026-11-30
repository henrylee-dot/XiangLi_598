"""Continuous motion between sparse targets (camera frames arrive at 13-25 Hz, servo goals are
written at 50 Hz). Without it every joint rushes to each new target and then waits for the
next one.

New targets are reached by linear interpolation over the measured frame interval, then a
critically damped second-order filter rounds the corners, so speed is continuous too.
Delay: about one frame interval / 2 + 2 / omega.
Pure Python (also runs on the robot's Orange Pi).
"""
import math


class MotionSmoother:
    def __init__(self, omega=25.0, interval=0.07, max_interval=0.15):
        self.omega = omega                # rad/s
        self.interval, self.max_interval = interval, max_interval
        self.target, self.start, self.age = None, None, 0.0
        self.x, self.v = None, None

    def reset(self, pose):
        self.target, self.start, self.age = dict(pose), dict(pose), 0.0
        self.x, self.v = dict(pose), {n: 0.0 for n in pose}

    def update(self, target, dt):
        """target: newest goal (same values again = nothing new). Returns the smoothed goal."""
        if self.x is None:
            self.reset(target)
        self.age += dt
        if target != self.target:
            if self.age < 0.5:  # a pause is not a frame interval
                self.interval += 0.2 * (min(max(self.age, 0.02), self.max_interval) - self.interval)
            self.start = self._line()
            self.target, self.age = dict(target), 0.0
        goal = self._line()
        w, e = self.omega, math.exp(-self.omega * dt)
        for n, g in goal.items():  # exact step of x'' = w^2 (g - x) - 2 w x'
            d = self.x[n] - g
            b = self.v[n] + w * d
            self.x[n] = g + (d + b * dt) * e
            self.v[n] = (self.v[n] - w * b * dt) * e
        return dict(self.x)

    def _line(self):
        a = min(1.0, self.age / self.interval)
        return {n: self.start[n] + a * (self.target[n] - self.start[n]) for n in self.target}
