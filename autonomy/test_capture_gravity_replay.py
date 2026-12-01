# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Replay measured signed increments through the public acquisition-scoped policy input."""
import gzip
import json
from pathlib import Path
import unittest

from motion_filter import MotionFilter


CASES = (("backward_handoff", 162, -.03931093),
         ("forward_handoff_and_dropout", 262, .04093502))
FIXTURES = Path(__file__).with_name("fixtures") / "motion_screen"


def replay(name, g, *, telemetry=True, cones=True):
    with gzip.open(FIXTURES / (name + ".json.gz"), "rt") as stream:
        fixture = json.load(stream)
    screen = MotionFilter(fixture["period_s"], fixture["calibration"], mode="screened")
    command = dict(speed_m_per_s=0., steering_rad=0.)
    result = {}
    for capture in fixture["captures"][:g+3]:
        seq = capture["sequence"]
        raw = dict(capture["native"])
        vector = raw.pop("gravity_rig_m_per_s2")
        available = vector is not None
        # As on the atomic ROS interface, the screen sees no gravity vector.
        state = ("available" if available else "unavailable") if telemetry else "unknown"
        raw.update(capture_sequence=seq, camera_generation="recording", tracking_epoch=1,
                   gravity_state=state, first_gravity_sequence=g if telemetry and seq >= g else None)
        points = capture["fresh_cones_xy_m"] if cones or seq != g+1 else []
        result[seq] = (raw, screen.update(raw, capture["exposure_ns"], command, capture["gyro"], points))
        command = capture["issued_command"]
    return result


class RecordedGravityHandoff(unittest.TestCase):
    def test_either_signed_native_increment_is_bridged_or_stopped_at_g_plus_one(self):
        for name, g, dx in CASES:
            with self.subTest(name=name):
                supported = replay(name, g)
                raw, applied = supported[g+1]
                self.assertTrue(raw["valid"])
                self.assertAlmostEqual(raw["delta"][0], dx, places=7)
                self.assertEqual((applied["rejection_rule"], applied["source"]),
                                 ("gravity_g_plus_1", "cone_gyro"))
                self.assertNotEqual(applied["delta"], raw["delta"])
                confirmation = supported[g+2][1]
                self.assertEqual((confirmation["reason"], confirmation["native_confirmations"]),
                                 ("confirming_native", 1))
                self.assertEqual(supported[g+3][1]["source"], "native")

                _, unsupported = replay(name, g, cones=False)[g+1]
                self.assertEqual((unsupported["rejection_rule"], unsupported["source"], unsupported["delta"]),
                                 ("gravity_g_plus_1", "stop", None))

    def test_withholding_gravity_alone_removes_the_mandatory_rejection(self):
        for name, g, _ in CASES:
            with self.subTest(name=name):
                inputs, control = replay(name, g, telemetry=False)[g+1]
                self.assertEqual(inputs["delta"], replay(name, g)[g+1][0]["delta"])
                self.assertIsNone(control["first_gravity_sequence"])
                self.assertNotEqual(control["rejection_rule"], "gravity_g_plus_1")
                if inputs["delta"][0] > 0:
                    self.assertEqual((control["source"], control["delta"]), ("native", inputs["delta"]))
                else:
                    self.assertEqual((control["source"], control["reason"]), ("cone_gyro", "native_inconsistent"))
