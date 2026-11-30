"""Quiet legs: removes pose-detection noise from the leg targets (before balance_filter.py).

Standing still, the detected knees jitter by about 1.6 deg and the robot rocks with them.
- One-Euro filter: strong smoothing while the legs move slowly, little while they move fast.
  One cut-off for all leg joints, so sums such as ankle = thigh + knee stay exact.
- Hold: once the legs are still for still_time they are locked, until some joint moves more
  than release away from the locked pose. The difference then fades in (no jump).
Arms pass through unchanged.
"""
import numpy as np

LEG_NAMES = [f'{s}_{j}_joint' for s in 'lr' for j in ('hip', 'thigh', 'knee', 'ankle', 'foot')]


class LegStabilizer:
    def __init__(self, min_cutoff=0.8, beta=4.0, release=0.10, still_speed=0.25,
                 still_time=0.5, fade=0.25):
        self.min_cutoff, self.beta = min_cutoff, beta  # Hz, Hz per rad/s
        self.release = release            # rad away from the locked pose that unlocks
        self.still_speed = still_speed    # rad/s that counts as still
        self.still_time = still_time      # s
        self.fade = fade                  # s, time constant of the unlock offset
        self.x = self.prev = None
        self.speed, self.still, self.t = 0.0, 0.0, None
        self.locked, self.offset = None, np.zeros(len(LEG_NAMES))

    @staticmethod
    def _alpha(cutoff, dt):
        r = 2.0 * np.pi * cutoff * dt
        return r / (r + 1.0)

    def update(self, q, t):
        """q: joint dict, t: time of the frame (s). Returns a joint dict."""
        z = np.array([q[n] for n in LEG_NAMES])
        if self.x is None:
            self.x, self.prev, self.t = z.copy(), z.copy(), t
            return dict(q)
        dt = float(np.clip(t - self.t, 1e-3, 0.5))
        self.t = t
        raw_speed = np.abs(z - self.prev).max() / dt
        self.prev = z
        self.speed += self._alpha(1.0, dt) * (raw_speed - self.speed)
        # Noise alone reads as still_speed or more: only speed above it opens the filter
        cutoff = self.min_cutoff + self.beta * max(0.0, self.speed - self.still_speed)
        step = self._alpha(cutoff, dt) * (z - self.x)
        self.x = self.x + step
        self.offset *= np.exp(-dt / self.fade)
        out = self.x + self.offset
        if self.locked is not None:
            if np.abs(self.x - self.locked).max() > self.release:
                self.offset, self.still = self.locked - self.x, 0.0
                self.locked = None
                out = self.x + self.offset
            else:
                out = self.locked
        else:
            self.still = self.still + dt if np.abs(step).max() / dt < self.still_speed else 0.0
            if self.still > self.still_time and np.abs(self.offset).max() < 0.005:
                self.locked = out = self.x.copy()
        res = dict(q)
        res.update(zip(LEG_NAMES, (float(v) for v in out)))
        return res
