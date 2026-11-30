# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from compare_camera_courses import record_trial, settings


class CameraComparisonTests(unittest.TestCase):
    def test_save_attempt_and_retry_only_a_pre_capture_accept_timeout(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            first, second = root / "warmup", root / "repeat"
            first.mkdir()
            second.mkdir()
            (first / "controller.log").write_text("conn, _ = listener.accept()\nTimeoutError: timed out")
            outcomes = [RuntimeError("controller exited with 1"), {"passed": True, "checks": {}}]
            with patch("compare_camera_courses.run_directory", side_effect=[first, second]), \
                 patch("compare_camera_courses.run", side_effect=outcomes) as runner:
                record_trial(settings("bend", "d455"), root / "index.json", [])
            self.assertEqual(runner.call_count, 2)
            [entry] = json.loads((root / "index.json").read_text())
            self.assertEqual((entry["run"], entry["startup_timeout"], entry["passed"]), ("repeat", "warmup", True))
            self.assertFalse(json.loads((first / "verification.json").read_text())["passed"])

    def test_keep_a_real_departure_as_the_result(self):
        result = {"passed": False, "trial_outcome": "left_course"}
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            with patch("compare_camera_courses.run_directory", return_value=root), \
                 patch("compare_camera_courses.run", return_value=result) as runner:
                record_trial(settings("circuit", "zed-2i"), root / "index.json", [])
            runner.assert_called_once()
            self.assertFalse(json.loads((root / "index.json").read_text())[0]["passed"])
