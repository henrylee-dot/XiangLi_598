#!/usr/bin/env python3
"""Pure-logic regression tests for the local IMU rate stabilizer."""
import math
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))

from imu_stabilizer import ImuRateStabilizer  # noqa: E402
from mini_joints import DEFAULT_POSE, limits_with_knee  # noqa: E402


class ImuRateStabilizerTest(unittest.TestCase):
    def setUp(self):
        self.pose = dict(DEFAULT_POSE)
        self.limits = limits_with_knee(2.25)

    def test_zero_gains_do_not_change_output(self):
        stabilizer = ImuRateStabilizer(self.limits)
        out = stabilizer.update(self.pose, self.pose, [1.0, 1.0, 1.0], 0.02, True)
        self.assertEqual(out, self.pose)
        self.assertFalse(stabilizer.info['active'])

    def test_pitch_rate_creates_opposing_bounded_ankle_correction(self):
        stabilizer = ImuRateStabilizer(
            self.limits, pitch_kd=1.0, cutoff=1000.0, deadband_rate=0.0,
            max_pitch=0.03, correction_speed=10.0, ramp_time=0.0)
        out = stabilizer.update(self.pose, self.pose, [1.0, 0.0, 0.0], 0.02, True)
        self.assertAlmostEqual(stabilizer.info['correction_pitch'], -0.03)
        self.assertAlmostEqual(out['l_ankle_joint'], self.pose['l_ankle_joint'] + 0.03)
        self.assertAlmostEqual(out['r_ankle_joint'], self.pose['r_ankle_joint'] - 0.03)

    def test_matching_planned_and_measured_rate_needs_no_correction(self):
        stabilizer = ImuRateStabilizer(
            self.limits, pitch_kd=0.1, cutoff=1000.0, deadband_rate=0.0,
            correction_speed=10.0, ramp_time=0.0)
        stabilizer.update(self.pose, self.pose, [0.0, 0.0, 0.0], 0.02, True)
        planned = dict(self.pose)
        planned['l_thigh_joint'] += 0.01
        planned['r_thigh_joint'] -= 0.01
        stabilizer.update(self.pose, planned, [0.5, 0.0, 0.0], 0.02, True)
        self.assertAlmostEqual(stabilizer.info['desired_pitch'], 0.5)
        self.assertAlmostEqual(stabilizer.info['measured_pitch'], 0.5)
        self.assertAlmostEqual(stabilizer.info['correction_pitch'], 0.0, places=6)

    def test_axis_sign_mapping(self):
        stabilizer = ImuRateStabilizer(
            self.limits, roll_axis='z', roll_sign=-1.0, roll_kd=0.1,
            cutoff=1000.0, deadband_rate=0.0, correction_speed=10.0,
            ramp_time=0.0)
        stabilizer.update(self.pose, self.pose, [0.0, 0.0, 0.4], 0.02, True)
        self.assertAlmostEqual(stabilizer.info['measured_roll'], -0.4)
        self.assertGreater(stabilizer.info['correction_roll'], 0.0)


if __name__ == '__main__':
    unittest.main()
