# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
import math
import unittest

from pan_sensitivity import replay_mismatch
from pan_servo import PanServo


class PanSensitivityTests(unittest.TestCase):
    def test_delayed_start_at_rest_gives_known_angle_and_gyro_residual(self):
        servo = PanServo()
        servo.submit(0, 1.)
        rows = [dict(sequence=i+1, stereo_timestamp_ns=t, apply_stereo_ns=t, pan_command=1.,
                     pan_angle_rad=servo.angle_at(t)) for i,t in enumerate(range(0,100_000_001,10_000_000))]
        ticks = [[0]]+[[t-5_000_000,t] for t in range(10_000_000,100_000_001,10_000_000)]
        angles, rates, screen_turns = replay_mismatch(rows, 15., 115., 200, ticks)
        self.assertAlmostEqual(max(angles), 10.35)
        self.assertAlmostEqual(max(rates), 690.)
        self.assertAlmostEqual(max(screen_turns), 6.9)
        exact_angles, exact_rates, exact_turns = replay_mismatch(rows, 0., 115., 200, ticks)
        self.assertLess(max(exact_angles), 1e-10)
        self.assertLess(max(exact_rates), 1e-10)
        self.assertLess(max(exact_turns), 1e-10)
        rows[-1]["pan_angle_rad"] += math.radians(1.)
        with self.assertRaises(ValueError):
            replay_mismatch(rows, 5., 115., 200, ticks)

    def test_motion_screen_uses_partial_native_first_and_held_last_sample(self):
        # Physical axis moves 0.69 deg between 9.5-10.5 ms; nominal moves between 8.5-9.5 ms.
        # Both arrive before either exposure, but a tail held at the prior native rate can
        # affect the integrated screen. At 11ms exposure there is no new 200Hz sample.
        nominal = PanServo()
        nominal.submit(8_500_000, .0115)
        times = [0, 11_000_000, 22_000_000]
        rows = [dict(sequence=i+1,stereo_timestamp_ns=t,apply_stereo_ns=(8_500_000 if i==0 else t),
                     pan_command=.0115,pan_angle_rad=nominal.angle_at(t)) for i,t in enumerate(times)]
        batches = [[0], [5_000_000,10_000_000], [15_000_000,20_000_000]]
        angles,rates,screen_turns = replay_mismatch(rows, 1., 115., 200, batches)
        self.assertEqual(max(angles), 0.)
        # Native rates differ by -69 deg/s at 10 ms and +69 deg/s at 15 ms.
        self.assertAlmostEqual(screen_turns[0], 69*.006)
        self.assertAlmostEqual(screen_turns[1], 69*.004)
