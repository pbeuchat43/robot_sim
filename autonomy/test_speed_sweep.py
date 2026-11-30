# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
import unittest

from speed_sweep import sweep


class SpeedSweep(unittest.TestCase):
    def test_continues_after_on_course_stop_and_compares_at_first_departure(self):
        calls = []
        def drive(speed, adaptive):
            calls.append((speed, adaptive))
            if adaptive or speed == .5:
                return "completed_lap"
            return "safe_stop" if speed == 1. else "left_course"

        self.assertTrue(sweep(drive))
        self.assertEqual(calls, [(.5, False), (1., False), (1.5, False),
                                 (1.5, False), (1.5, True), (1.5, True), (.5, False)])

    def test_integrity_failure_interrupts_sweep(self):
        with self.assertRaises(RuntimeError):
            sweep(lambda *_: "verification_failed")
