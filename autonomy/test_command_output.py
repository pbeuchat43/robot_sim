# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
import math
import unittest

from command_output import finalize_command
from pan_policy import PanPolicy


class CommandOutputTests(unittest.TestCase):
    def test_odometry_off_accepts_fresh_command_at_deadline(self):
        decision = dict(speed_m_per_s=0.4, steering_rad=-0.2)
        for mode, age, limit, drives in (
            ("off", 20, 20, True),
            ("vio", 20, 20, False),
            ("vo", 20, 20, False),
            ("off", 21, 20, False),
            ("off", 0, None, False),
        ):
            with self.subTest(mode=mode, age=age, limit=limit):
                out = finalize_command(42, decision, dict(valid=False), odometry_mode=mode,
                                       detector_age_ns=lambda: age, max_age_ns=limit)
                self.assertEqual(out.command, dict(sequence=42,
                    speed_m_per_s=0.4 if drives else 0.0, steering_rad=-0.2 if drives else 0.0))
                self.assertEqual(out.fresh, limit is not None and age <= limit)
                self.assertEqual(out.age_ns, age)

    def test_expiry_during_pan_scoring_counts_as_one_lost_capture(self):
        pan = PanPolicy("preview")
        pan_inputs = dict(dt_s=0.1, pan_rad=0., rgb_half_fov_rad=math.pi / 4)
        driving = dict(state="driving", path=[[0.3, 0.], [1., 0.3]],
                       speed_m_per_s=0.6, steering_rad=0.2)
        pan.update(driving, **pan_inputs)
        pan.update(driving, fresh=False, **pan_inputs)
        last_command = pan.command_angle
        ages = iter([9, 11, 12])
        out = finalize_command(3, driving, dict(valid=True), odometry_mode="vio",
                               detector_age_ns=ages.__next__, max_age_ns=10,
                               pan=pan, pan_inputs=pan_inputs)
        self.assertFalse(out.fresh)
        self.assertEqual(out.age_ns, 12)
        self.assertEqual((out.command["speed_m_per_s"], out.command["steering_rad"]), (0., 0.))
        self.assertEqual(out.pan_record["mode"], "stale_hold")
        self.assertAlmostEqual(out.pan_record["lost_s"], 0.2)
        self.assertEqual(out.pan.command_angle, last_command)
