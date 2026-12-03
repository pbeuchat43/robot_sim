# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Replay a recorded Isaac drive through the planner and final command checks."""
from collections import Counter
from functools import partial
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
        trace = self.load_and_replay("search_reacquired.json.gz", "search_reacquired.toml", captures=26,
                                     expectations="search_current_exposure.json.gz")
        frames = trace["frames"]
        self.assertEqual([f["sequence"] for f in frames if f["max_age_ns"] is None], list(range(13, 25)))
        self.assertEqual([f["sequence"] for f in frames if f["expected"]["search_phase"] == "hold"],
                         list(range(22, 25)))
        reacquired = frames[24]["expected"]
        self.assertEqual((reacquired["state"], reacquired["pan_mode"], reacquired["search_phase"]),
                         ("driving", "preview", "idle"))
        self.assertGreater(reacquired["command"]["speed_m_per_s"], 0.)

    def load_and_replay(self, filename, profile_name, captures, *, expectations=None):
        with gzip.open(FIXTURE / filename, "rt") as stream:
            trace = json.load(stream)
        if expectations:
            # The Off geometry contract changed after this camera recording.
            with gzip.open(FIXTURE / expectations, "rt") as stream:
                oracle = json.load(stream)
            self.assertEqual(oracle["recording_sha256"], hashlib.sha256((FIXTURE / filename).read_bytes()).hexdigest())
            for frame, expected in zip(trace["frames"], oracle["expected"], strict=True):
                self.assertEqual(frame["sequence"], expected["command"]["sequence"])
                frame["expected"] = expected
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

        from cone_policy.session import Capture, PolicySession
        from policy import Policy

        settings = trace["settings"]
        now_ns = 0
        session = PolicySession(odometry_mode=settings["odometry"], motion_input="screened",
                                pan_rule=settings["pan_rule"], auto_recover=False, clock_ns=lambda: now_ns,
                                planner_factory=partial(Policy, speed_m_per_s=settings["speed_m_per_s"],
                                                        adaptive=settings["adaptive"], offset_mode=settings["offset_mode"]))
        frames = trace["frames"]
        self.assertEqual([frame["sequence"] for frame in frames], list(range(1, captures + 1)))

        for frame in frames:
            sequence = frame["sequence"]
            with self.subTest(capture=sequence):
                expected = frame["expected"]
                delta = frame["delta"]
                # Reproduce the recorded dispatch age on the same clock as acquisition.
                exposure_ns = round(sequence * frame["dt_s"] * 1e9)
                now_ns = exposure_ns + frame["command_age_ns"]
                result = session.step(Capture(
                    sequence=sequence, acquisition_ns=exposure_ns, exposure_ns=exposure_ns, dt_s=frame["dt_s"],
                    observations=frame["observations"], motion={"valid": delta is not None, "delta": delta},
                    max_age_ns=frame["max_age_ns"], pan_rad=frame["estimated_pan_rad"],
                    rgb_half_fov_rad=trace["rgb_half_fov_rad"]))
                decision, output = result.decision, result.output

                for key in ("path_mode", "state", "reason"):
                    self.assertEqual(decision[key], expected[key], key)
                # A gate is an unordered pair of cones; the list of successive gates is ordered.
                self.assertEqual([sorted(pair) for pair in decision["gate_cone_ids"]],
                                 expected["gate_cone_ids"])
                self.assertEqual(decision.get("boundary_cone_ids", []), expected["boundary_cone_ids"])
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
                for key in ("speed_m_per_s", "steering_rad", "pan_command"):
                    self.assertAlmostEqual(output.command[key], expected["command"][key],
                                           delta=ABS_TOL, msg=f"capture {sequence}, {key}")
        return trace


if __name__ == "__main__":
    unittest.main()
