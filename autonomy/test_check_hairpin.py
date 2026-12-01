# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
from pathlib import Path
import unittest

from recorded_schema import decode_record
from check_hairpin import CONTROL_HZ, DT, SUBSTEPS, check
from plant import Actuators, Pose, step


class HairpinFeasibility(unittest.TestCase):
    def test_recorded_outcome_and_swept_margins(self):
        measured = check()
        self.assertTrue(measured["passed"])
        self.assertAlmostEqual(measured["arc_radius_m"], 1.06)
        self.assertAlmostEqual(measured["survey_arc_yaw_deg"], -180.)
        self.assertGreater(measured["swept_lane_margin_lower_bound_m"], .33)
        self.assertGreater(measured["swept_cone_flange_clearance_lower_bound_m"], .33)
        self.assertEqual(measured["achieved_arc_speed_range_m_per_s"], [.5,.5])
        path = Path(__file__).resolve().parents[1] / "docs/technical-hairpin-feasibility.json"
        recorded = decode_record(path.read_bytes())
        self.assertEqual(measured.keys(), recorded.keys())
        for key, value in measured.items():
            if isinstance(value, float):
                self.assertAlmostEqual(value, recorded[key], places=8, msg=key)
            elif isinstance(value, list):
                self.assertEqual(len(value), len(recorded[key]), key)
                for a,b in zip(value,recorded[key]):
                    self.assertAlmostEqual(a, b, places=8, msg=key)
            else:
                self.assertEqual(value, recorded[key], key)

    def test_clearance_substeps_match_the_native_command_step(self):
        initial = Pose(1.,2.,.8), Actuators(.1,-.27)
        direct = step(*initial,.5,.30,1/CONTROL_HZ,"limited")
        subdivided = initial
        for _ in range(SUBSTEPS):
            subdivided = step(*subdivided,.5,.30,DT,"limited")
        for a,b in zip(direct,subdivided):
            for k in vars(a):
                self.assertAlmostEqual(getattr(a,k),getattr(b,k),places=12)
