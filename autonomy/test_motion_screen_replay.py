# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Golden Isaac captures at the native VIO -> screened chassis motion boundary."""
import gzip
import json
import math
from pathlib import Path
import unittest

from motion_filter import MotionFilter


FIXTURES = Path(__file__).with_name("fixtures") / "motion_screen"


class MotionScreenReplay(unittest.TestCase):
    def replay(self, name, capture_count):
        path = FIXTURES / (name + ".json.gz")
        self.assertTrue(path.is_file(), f"Missing portable motion fixture: {path.name}")
        with gzip.open(path, "rt") as stream:
            trace = json.load(stream)
        self.assertEqual(trace["schema_version"], 2)
        self.assertEqual(len(trace["captures"]), capture_count)
        screen = MotionFilter(trace["period_s"], trace["calibration"], mode="screened")
        previous_command = {"speed_m_per_s": 0.0, "steering_rad": 0.0}
        for sequence, capture in enumerate(trace["captures"], start=1):
            context = f"{name}, capture {sequence}"
            self.assertEqual(capture["sequence"], sequence, context)
            if capture["reanchor"]:
                screen.reanchor()
            actual = screen.update(capture["native"], capture["exposure_ns"], previous_command,
                                   capture["gyro"], capture["fresh_cones_xy_m"])
            previous_command = capture["issued_command"]
            expected = capture["expected"]
            for field in ("valid", "source", "reason", "rejection_rule", "first_gravity_sequence",
                          "latched", "bridge_steps", "native_confirmations"):
                self.assertEqual(actual[field], expected[field], f"{context}: {field}")
            if expected["delta"] is None:
                self.assertIsNone(actual["delta"], context)
            else:
                self.assertIsNotNone(actual["delta"], context)
                self.assertEqual(len(actual["delta"]), 3, context)
                for value, target in zip(actual["delta"], expected["delta"]):
                    self.assertTrue(math.isclose(value, target, rel_tol=0, abs_tol=1e-8),
                                    f"{context}: delta {actual['delta']} != {expected['delta']}")
        return trace["captures"]

    def test_backward_gravity_handoff_recovers_native_motion(self):
        captures = self.replay("backward_handoff", 165)
        # In this recording gravity first appeared at 162, then VIO reported a reversal.
        handoff = captures[163 - 1]
        self.assertLess(handoff["native"]["delta"][0], 0)
        self.assertEqual(handoff["expected"]["rejection_rule"], "gravity_g_plus_1")
        self.assertEqual([row["expected"]["source"] for row in captures[161:165]],
                         ["native", "cone_gyro", "cone_gyro", "native"])

    def test_forward_gravity_handoff_then_dropout_latch_and_reanchor(self):
        captures = self.replay("forward_handoff_and_dropout", 448)
        handoff = captures[263 - 1]
        self.assertGreater(handoff["native"]["delta"][0], 0)
        self.assertEqual(handoff["expected"]["rejection_rule"], "gravity_g_plus_1")
        self.assertEqual(captures[265 - 1]["expected"]["source"], "native")
        self.assertEqual([row["sequence"] for row in captures
                          if row["native"]["reason"] == "test_vio_dropout"], list(range(366, 374)))
        self.assertEqual(captures[370 - 1]["expected"]["reason"], "recovery_budget_exhausted")
        self.assertTrue(captures[374 - 1]["native"]["valid"])
        self.assertTrue(captures[374 - 1]["expected"]["latched"])
        self.assertEqual([row["sequence"] for row in captures if row["reanchor"]], [447])
        self.assertEqual(captures[448 - 1]["expected"]["source"], "native")


if __name__ == "__main__":
    unittest.main()
