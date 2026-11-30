# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
import io
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import time
from types import SimpleNamespace
import unittest

from perceive import LiveViews, key


class CheckIdentity:
    def check_result(self, frame, result):
        assert frame.capture == result.capture


class LiveConeViews(unittest.TestCase):
    def setUp(self):
        self.tmp = TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.ipc = Path(self.tmp.name)
        self.views = LiveViews(self.ipc, io.StringIO(), True, CheckIdentity(),
                               lambda result, frame, transform: result.points)

    def frame(self, seq, points, max_age_ns=500_000_000):
        now = time.monotonic_ns()
        ref = SimpleNamespace(source_id="sim", generation="generation", stream_id="rgbd",
                              sequence=seq, acquisition_ns=now)
        self.views.register(SimpleNamespace(capture=ref), 1/30)
        return SimpleNamespace(capture=ref, points=points, completed_ns=now, max_frame_age_ns=max_age_ns)

    def motion(self, result, valid=True, delta=(0., 0., 0.)):
        self.views.motion(key(result.capture),
                          dict(valid=valid, delta=delta, reason="tracked" if valid else "tracking_lost",
                               backend="nvidia_cuvslam_stereo_inertial", imu={"registered_count": 8},
                               image_timestamp_ns=result.capture.acquisition_ns))

    def packet(self, kind):
        return json.loads((self.ipc / (kind + ".json")).read_text())

    def test_independent_arrivals_confirm_then_predict(self):
        one = self.frame(1, [[2., 0.]])
        self.views.detection(one, None)
        self.assertEqual(self.packet("raw")["points"], [[2., 0.]])
        self.assertFalse((self.ipc / "filtered.json").exists())
        self.motion(one)
        self.assertEqual(self.packet("filtered")["points"], [])  # unconfirmed
        two = self.frame(2, [[1.98, 0.]])
        self.motion(two)
        self.assertEqual(self.packet("filtered")["sequence"], 1)
        self.views.detection(two, None)
        filtered = self.packet("filtered")
        self.assertEqual(filtered["predicted"], [False])
        self.assertGreater(filtered["points"][0][0], 1.98)
        self.assertLess(filtered["points"][0][0], 2.)
        self.assertEqual(filtered["raw_ready_ns"], self.packet("raw")["ready_ns"])
        self.assertGreaterEqual(filtered["ready_ns"], filtered["raw_ready_ns"])
        three = self.frame(3, [])
        self.views.detection(three, None)
        self.motion(three, delta=(.05, 0., 0.))
        predicted = self.packet("filtered")
        self.assertEqual(self.packet("raw")["points"], [])
        self.assertEqual(predicted["predicted"], [True])
        self.assertAlmostEqual(predicted["points"][0][0], filtered["points"][0][0]-.05)
        self.assertTrue(self.views.drained())

    def test_loss_clears_immediately_even_when_detector_is_delayed(self):
        for seq in (1, 2):
            result = self.frame(seq, [[1., .4]])
            self.motion(result)
            self.views.detection(result, None)
        self.assertTrue(self.packet("filtered")["points"])
        lost = self.frame(3, [[1., .4]])
        self.motion(lost, False)
        self.assertEqual(self.packet("filtered")["status"], "tracking_lost")
        self.assertEqual(self.packet("filtered")["points"], [])
        self.assertEqual(self.packet("raw")["sequence"], 2)
        self.views.detection(lost, None)
        self.assertEqual(self.packet("raw")["points"], [[1., .4]])
        self.assertTrue(self.views.drained())

    def test_missed_and_expired_source_never_reuse_old_tracks(self):
        for seq in (1, 2):
            result = self.frame(seq, [[2., .3]])
            self.motion(result)
            self.views.detection(result, None)
        missing = self.frame(3, [[2., .3]])
        self.motion(missing)
        newer = self.frame(4, [[2., .3]])
        self.motion(newer)
        self.views.detection(newer, None)
        self.assertFalse(self.packet("filtered")["points"])
        self.views.detection(missing, None)
        self.assertEqual(self.packet("raw")["sequence"], 4)
        stale = self.frame(5, [[2., .3]], max_age_ns=0)
        self.motion(stale)
        self.views.detection(stale, None)
        self.assertEqual(self.packet("raw")["status"], "stale")
        self.assertEqual(self.packet("filtered")["status"], "stale")
        self.assertFalse(self.packet("filtered")["points"])
