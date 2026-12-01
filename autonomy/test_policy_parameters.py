# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
import hashlib
import json
import math
import os
from pathlib import Path
import re
import subprocess
import sys
from tempfile import TemporaryDirectory
from textwrap import dedent
import unittest
from unittest.mock import patch

from policy_parameters import DEFAULT_FILE, PROFILE_ENV, load_parameters, recorded_parameter_file


class PolicyParameterTests(unittest.TestCase):
    def setUp(self):
        self.defaults = DEFAULT_FILE.read_bytes()
        folder = TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.folder = Path(folder.name)
        self.profile = self.folder / "policy_parameters.toml"

    def setting(self, name, toml_value):
        group, key = name.split(".")
        before, header, tail = self.defaults.decode().partition(f"[{group}]\n")
        self.assertTrue(header, group)
        section, following_header, after = tail.partition("\n[")
        updated, count = re.subn(rf"^{key}\s*=.*$", f"{key} = {toml_value}",
                                 section, flags=re.MULTILINE)
        self.assertEqual(count, 1, name)
        return (before + header + updated + following_header + after).encode()

    def run_with_profile(self, contents, script):
        self.profile.write_bytes(contents)
        output = subprocess.check_output(
            [sys.executable, "-c", dedent(script)], text=True, cwd=Path(__file__).resolve().parent,
            env={**os.environ, PROFILE_ENV: str(self.profile)},
        )
        return json.loads(output)

    def test_preview_distance_changes_camera_target_on_same_corner(self):
        script = """
            import json
            from pan_policy import PanPolicy

            corner = {"state": "driving", "path": [(0., 0.), (1., 0.), (1., 2.)]}
            decision = PanPolicy("preview").update(corner, 0.1, 0., 0.5)
            print(json.dumps(decision["target_rad"]))
        """
        near = self.run_with_profile(self.setting("pan.preview_distance_m", "0.5"), script)
        far = self.run_with_profile(self.setting("pan.preview_distance_m", "1.5"), script)
        self.assertEqual(near, 0.)
        self.assertAlmostEqual(far, math.atan2(0.5, 1.))

    def test_explicit_runner_speed_overrides_profile_default(self):
        speeds = self.run_with_profile(self.setting("modes.cruise_speed_m_per_s", "0.75"), """
            import json
            import sys
            from unittest.mock import patch
            import run

            speeds = []
            with patch.object(run, "run_directory"), patch.object(run, "run", return_value={"passed": True}) as drive:
                for options in ([], ["--speed-m-per-s", "1.25"]):
                    with patch.object(sys, "argv", ["run.py", *options]), patch("builtins.print"):
                        assert run.main() == 0
                    speeds.append(drive.call_args.args[0].speed_m_per_s)
            print(json.dumps(speeds))
        """)
        self.assertEqual(speeds, [0.75, 1.25])

    def test_bare_launcher_uses_the_recent_fixed_controller_settings(self):
        result = self.run_with_profile(self.defaults, """
            import json
            import sys
            from unittest.mock import patch
            import run

            with patch.object(sys, "argv", ["run.py"]), patch.object(run, "run_directory"), \
                    patch.object(run, "run", return_value={"passed": True}) as drive, patch("builtins.print"):
                assert run.main() == 0
            args = drive.call_args.args[0]
            print(json.dumps([args.camera_model, args.odometry, args.vio_motion, args.fps, args.speed_m_per_s,
                              args.offset_mode, args.pan_rule, args.plant, args.command_delay_ms,
                              args.adaptive, args.auto_recover, run.PARAMS.continuation.enabled,
                              run.PARAMS.pursuit.lookahead_m, run.PARAMS.pan.pursuit_preview_radius_m, args.frames]))
        """)
        self.assertEqual(result, ["d455", "vio", "screened", 30, 1.0, "remembered", "pursuit-preview", "limited",
                                  0., False, False, False, 1., 1., 225])

    def test_original_controller_defaults_to_its_only_supported_offset(self):
        result = self.run_with_profile(self.setting("modes.offset_mode", '"remembered"'), """
            import json
            import sys
            from unittest.mock import patch
            import run

            with patch.object(sys, "argv", ["run.py", "--policy-version", "original"]), \
                    patch.object(run, "run_directory"), patch.object(run, "run", return_value={"passed": True}) as drive, \
                    patch("builtins.print"):
                assert run.main() == 0
            args = drive.call_args.args[0]
            try:
                with patch.object(sys, "argv", ["run.py", "--policy-version", "original", "--offset-mode", "remembered"]), \
                        patch("sys.stderr"):
                    run.main()
            except SystemExit as error:
                print(json.dumps([args.offset_mode, args.vio_motion, error.code]))
        """)
        self.assertEqual(result, ["fixed", "raw", 2])

    def test_camera_circle_on_curved_path_clamps_to_support_and_leaves_wheels_alone(self):
        script = """
            import json
            from pan_policy import PanPolicy
            path = [(-.16, 0.), (.84, 0.), (.84, 1.)]
            view = dict(state='driving', path=path, target=[.84, 0.], lookahead_m=1.)
            pan = PanPolicy('pursuit-preview')
            result = pan.update(view, .1, 0., .5, ego_delta=(.1, 0., 0.))
            stale = pan.update(view, .6, 0., .5, fresh=False)
            print(json.dumps([result, stale, view['target']]))
        """
        for radius, point, actual, source in (
                (0., [.84, 0.], 1., "wheel_target"),
                (.5, [.34, 0.], .5, "circle_intersection"),
                (1.25, [.84, .75], 1.25, "circle_intersection"),
                (2., [.84, 1.], math.sqrt(2), "supported_endpoint"),
                (.05, [.84, 0.], 1., "wheel_target_fallback")):
            with self.subTest(radius=radius):
                result, stale, wheel_target = self.run_with_profile(
                    self.setting("pan.pursuit_preview_radius_m", str(radius)), script)
                self.assertEqual(wheel_target, [.84, 0.])
                self.assertEqual(result["pursuit_target_xy"], wheel_target)
                self.assertEqual(result["preview_target_source"], source)
                self.assertEqual(result["preview_requested_radius_m"], radius or 1.)
                self.assertAlmostEqual(result["preview_actual_radius_m"], actual)
                for value, expected in zip(result["preview_target_xy"], point, strict=True):
                    self.assertAlmostEqual(value, expected)
                self.assertAlmostEqual(result["predicted_target_xy"][0], result["offset_target_xy"][0] - .1)
                self.assertEqual(stale["mode"], "search")
                self.assertNotIn("preview_target_xy", stale)

    def test_invalid_fields_report_the_setting(self):
        unknown = self.defaults.replace(b"[motion]", b"[motion]\nunknown_motion_threshold = 0.13")
        for contents, key in (
                (unknown, "unknown_motion_threshold"),
                (self.setting("motion.max_bridge_steps", '"four"'), "motion.max_bridge_steps"),
                (self.setting("motion.min_cone_pairs", "1"), "motion.min_cone_pairs")):
            with self.subTest(key=key), self.assertRaisesRegex(ValueError, re.escape(key)):
                load_parameters(contents, self.defaults)

    def test_search_budget_and_curvature_bounds(self):
        for key, bad in (("pan.search_cycles", "-1"), ("pan.search_cycles", "1.5"),
                         ("pan.pursuit_preview_radius_m", "-0.1"), ("pan.pursuit_preview_radius_m", "inf"),
                         ("pan.max_lateral_width_fraction", "0.51"), ("pan.curvature_gain_m2", "-0.1"),
                         ("pan.command_rate_deg_per_s", "0")):
            with self.subTest(key=key), self.assertRaises(ValueError):
                load_parameters(self.setting(key, bad), self.defaults)
        off = load_parameters(self.setting("pan.search_cycles", "0"), self.defaults)
        self.assertEqual(off.pan.search_cycles, 0)

    def test_first_release_profile_loads_for_archived_run(self):
        new_fields = ("search_cycles", "search_hold_s", "curvature_gain_m2", "curvature_sample_m",
                      "max_lateral_width_fraction", "boundary_support_radius_m", "pursuit_preview_radius_m")
        before = self.defaults.decode()
        for field in new_fields:
            before = re.sub(rf"^{field} = .*\n", "", before, flags=re.MULTILINE)
        before = before.replace("[pan]\n", "[pan]\nsearch_direction_deadband_deg = 3.0\n"
                                "search_amplitude_deg = 40.0\nsearch_rate_deg_per_s = 42.0\n")
        profile = load_parameters(before.encode(), self.defaults)
        self.assertEqual(profile.pan.pursuit_preview_radius_m, 0.)
        self.assertEqual(profile.pan.search_cycles, load_parameters(self.defaults, self.defaults).pan.search_cycles)
        with self.assertRaises(ValueError):
            load_parameters(before.replace("search_amplitude_deg", "misspelled").encode(), self.defaults)

    def test_pre_camera_radius_profile_replays_with_wheel_target_and_strict_keys(self):
        previous = re.sub(b"^pursuit_preview_radius_m = .*\n", b"", self.defaults, flags=re.MULTILINE)
        profile = load_parameters(previous, self.defaults)
        self.assertEqual(profile.pan.pursuit_preview_radius_m, 0.)
        with self.assertRaisesRegex(ValueError, "misspelled"):
            load_parameters(previous.replace(b"curvature_gain_m2", b"misspelled"), self.defaults)

    def test_archived_profile_with_retired_row_target_bearing(self):
        old = re.sub(b"^max_target_lateral_fraction = .*\n", b"", self.defaults, flags=re.MULTILINE)
        old = old.replace(b"[boundary]\n", b"[boundary]\nmax_target_lateral_fraction = 0.54\n")
        selected = load_parameters(old, self.defaults)
        self.assertFalse(hasattr(selected.boundary, "max_target_lateral_fraction"))
        with self.assertRaisesRegex(ValueError, "misspelled"):
            load_parameters(old.replace(b"max_target_lateral_fraction", b"misspelled"), self.defaults)

    def test_recorded_hash_covers_exact_profile_bytes(self):
        from pan_servo import recorded_pan_pivot

        self.assertEqual(recorded_pan_pivot(self.folder, {}), (-.080, 0., .340))
        contents = self.setting("pan.pivot_xyz_m", "[-0.15, 0.01, 0.32]")
        self.profile.write_bytes(contents)
        setup = {"policy_parameters_sha256": hashlib.sha256(contents).hexdigest()}
        self.assertEqual(recorded_parameter_file(self.folder, setup), self.profile.resolve())
        self.assertEqual(recorded_pan_pivot(self.folder, setup), (-.15, .01, .32))
        self.profile.write_bytes(contents + b"\n# Edited after capture\n")
        with self.assertRaisesRegex(ValueError, "do not match"):
            recorded_parameter_file(self.folder, setup)

    def test_recordings_before_parameter_snapshots_keep_their_original_fallback(self):
        source = recorded_parameter_file(self.folder, {})
        parameters = load_parameters(source.read_bytes(), self.defaults)
        self.assertEqual((parameters.modes.camera_model, parameters.modes.odometry,
                          parameters.modes.cruise_speed_m_per_s, parameters.modes.offset_mode,
                          parameters.modes.fps, parameters.modes.plant),
                         ("generic", "vo", 0.5, "fixed", 12, "ideal"))
        self.assertNotEqual(source, DEFAULT_FILE)
        with self.assertRaises(FileNotFoundError):
            recorded_parameter_file(self.folder, {"policy_parameters_sha256": "missing"})

    def test_historical_uturn_wheel_sweep_still_couples_the_camera(self):
        import run_uturn_lookahead
        # Inspect the profile passed to the simulator before starting Isaac.
        def check_profile(*args, env, **kwargs):
            selected = load_parameters(Path(env[PROFILE_ENV]).read_bytes(), self.defaults)
            self.assertEqual(selected.pursuit.lookahead_m, .6)
            self.assertEqual(selected.pan.pursuit_preview_radius_m, 0.)
            raise InterruptedError
        with patch.object(run_uturn_lookahead.subprocess, "run", side_effect=check_profile):
            with self.assertRaises(InterruptedError):
                run_uturn_lookahead.trial(self.folder, ("marked", "east", .6), 82, 820, 0.)


if __name__ == "__main__":
    unittest.main()
