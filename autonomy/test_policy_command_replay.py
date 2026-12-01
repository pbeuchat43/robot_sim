# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Replay a recorded Isaac drive through the planner and final command checks."""
from collections import Counter
import gzip
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import unittest

import numpy as np

from policy_parameters import PARAMETER_BYTES, PROFILE_ENV


FIXTURE = Path(__file__).resolve().parent / "fixtures" / "policy_command"
ABS_TOL = 1e-8


class PolicyCommandReplayTests(unittest.TestCase):
    def test_full_d455_bend_matches_recorded_commands_and_selected_path(self):
        trace = self.load_and_replay("d455_bend.json.gz", "policy_parameters.toml", captures=225)
        self.assertEqual(Counter(frame["expected"]["path_mode"] for frame in trace["frames"]),
                         {"none": 1, "bilateral_delaunay": 212, "single_boundary": 12})
        self.assertEqual(trace["frames"][212]["expected"]["path_mode"], "bilateral_delaunay")
        self.assertEqual(trace["frames"][213]["expected"]["path_mode"], "single_boundary")

    def test_search_holds_then_resumes_preview_on_reacquisition(self):
        trace = self.load_and_replay("search_reacquired.json.gz", "search_reacquired.toml", captures=26)
        frames = trace["frames"]
        self.assertEqual([f["sequence"] for f in frames if f["max_age_ns"] is None], list(range(13, 25)))
        self.assertEqual([f["sequence"] for f in frames if f["expected"]["search_phase"] == "hold"],
                         list(range(22, 26)))
        reacquired = frames[-1]["expected"]
        self.assertEqual((reacquired["state"], reacquired["pan_mode"], reacquired["search_phase"]),
                         ("driving", "preview", "idle"))
        self.assertGreater(reacquired["command"]["speed_m_s"], 0.)

    def load_and_replay(self, filename, profile_name, captures):
        with gzip.open(FIXTURE / filename, "rt") as stream:
            trace = json.load(stream)
        snapshot = FIXTURE / profile_name
        profile = snapshot.read_bytes()
        self.assertEqual(hashlib.sha256(profile).hexdigest(), trace["policy_parameters_sha256"])
        if profile != PARAMETER_BYTES:
            # Policy settings are immutable after import. Keep the rest of discovery on
            # its selected profile while replaying this drive with its recorded values.
            test_name = ".".join(self.id().rsplit(".", 2)[-2:])
            result = subprocess.run(
                [sys.executable, __file__, test_name],
                env={**os.environ, PROFILE_ENV: str(snapshot)}, text=True, capture_output=True)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            return trace

        from command_output import finalize_command
        from pan_policy import PanPolicy
        from pan_servo import PAN_PIVOT_M
        from policy import Policy

        settings = trace["settings"]
        planner = Policy(speed_m_s=settings["speed_m_s"], adaptive=settings["adaptive"],
                         offset_mode=settings["offset_mode"])
        pan = PanPolicy(settings["pan_rule"])
        frames = trace["frames"]
        self.assertEqual([frame["sequence"] for frame in frames], list(range(1, captures + 1)))
        previous_speed = 0.

        for frame in frames:
            sequence = frame["sequence"]
            with self.subTest(capture=sequence):
                expected = frame["expected"]
                delta = frame["delta"]
                speed_reference = previous_speed if settings["odometry"] == "off" else None
                decision = planner.step(delta=delta, observations=frame["observations"],
                                        dt=frame["dt_s"], uncompensated_speed_m_s=speed_reference)

                # These frames stayed fresh (or unmatched) through command dispatch.
                # Replay the recorded age instead of querying a new machine's clock.
                output = finalize_command(
                    sequence, decision, {"valid": delta is not None, "delta": delta},
                    odometry_mode=settings["odometry"], detector_age_ns=lambda: frame["command_age_ns"],
                    max_age_ns=frame["max_age_ns"], pan=pan,
                    pan_inputs=dict(dt_s=frame["dt_s"], pan_rad=frame["estimated_pan_rad"],
                                    rgb_half_fov_rad=trace["rgb_half_fov_rad"],
                                    pivot_xy=PAN_PIVOT_M[:2], ego_delta=delta))
                pan = output.pan
                previous_speed = output.command["speed_m_s"]

                for key in ("path_mode", "state", "reason"):
                    self.assertEqual(decision[key], expected[key], key)
                # A gate is an unordered pair of cones; the list of successive gates is ordered.
                self.assertEqual([sorted(pair) for pair in decision["gate_track_ids"]],
                                 expected["gate_track_ids"])
                self.assertEqual(decision.get("boundary_track_ids", []), expected["boundary_track_ids"])
                np.testing.assert_allclose(decision["path"], expected["path"], rtol=0, atol=ABS_TOL)
                width = expected["remembered_width_m"]
                if width is None:
                    self.assertIsNone(decision["remembered_width_m"])
                else:
                    self.assertAlmostEqual(decision["remembered_width_m"], width, delta=ABS_TOL)

                self.assertEqual(output.fresh, expected["fresh"])
                self.assertEqual(output.pan_record["mode"], expected["pan_mode"])
                self.assertEqual(output.pan_record["search_phase"], expected["search_phase"])
                self.assertEqual(output.command.keys(), expected["command"].keys())
                self.assertEqual(output.command["sequence"], expected["command"]["sequence"])
                for key in ("speed_m_s", "steering_rad", "pan_command"):
                    self.assertAlmostEqual(output.command[key], expected["command"][key],
                                           delta=ABS_TOL, msg=f"capture {sequence}, {key}")
        return trace


if __name__ == "__main__":
    unittest.main()
