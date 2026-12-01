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

    def frame(self, seq, points, max_age_ns=500_000_000, **display):
        now = time.monotonic_ns()
        ref = SimpleNamespace(source_id="sim", generation="generation", stream_id="rgbd",
                              sequence=seq, acquisition_ns=now)
        self.views.register(SimpleNamespace(capture=ref), 1/30, **display)
        return SimpleNamespace(capture=ref, points=points, completed_ns=now, max_frame_age_ns=max_age_ns)

    def motion(self, result, valid=True, delta=(0., 0., 0.)):
        self.views.motion(key(result.capture),
                          dict(valid=valid, delta=delta, reason="tracked" if valid else "tracking_lost",
                               backend="nvidia_cuvslam_stereo_inertial", imu={"registered_count": 8},
                               image_timestamp_ns=result.capture.acquisition_ns))

    def packet(self, kind):
        return json.loads((self.ipc / (kind + ".json")).read_text())

    def test_pace_reference_follows_its_capture_and_never_enters_cone_estimates(self):
        ref = dict(xy=[2., .4], yaw_rad=.3)
        first = self.frame(1, [], pace_reference=ref, pace_reset_epoch=1)
        second = self.frame(2, [], pace_reference=None, pace_reset_epoch=2)
        for item, expected, epoch in [(first, ref, 1), (second, None, 2)]:
            self.motion(item)
            self.views.detection(item, None)
            for kind in ("raw", "filtered"):
                packet = self.packet(kind)
                self.assertEqual(packet["pace_reference"], expected)
                self.assertEqual(packet["pace_reset_epoch"], epoch)
                self.assertEqual(packet["point_count"], 0)

    def test_teleport_discards_pending_results_and_starts_fresh_cone_estimates(self):
        for seq in (1, 2):
            item = self.frame(seq, [[1., .4]])
            self.motion(item)
            self.views.detection(item, None)
        old_ids = self.packet("filtered")["cone_ids"]
        delayed = self.frame(3, [[1., .4]])
        self.motion(delayed)
        fresh = self.frame(4, [[1., .4]], manual_reset_epoch=1)
        self.views.detection(delayed, None)
        self.assertEqual(self.packet("raw")["sequence"], 2)
        self.views.detection(fresh, None)
        self.motion(fresh)
        self.assertEqual(self.packet("filtered")["cone_ids"], [])
        next_item = self.frame(5, [[1., .4]], manual_reset_epoch=1)
        self.motion(next_item)
        self.views.detection(next_item, None)
        for kind in ("raw", "filtered"):
            self.assertEqual(self.packet(kind)["manual_reset_epoch"], 1)
        self.assertEqual(len(self.packet("filtered")["cone_ids"]), 1)
        self.assertTrue(set(old_ids).isdisjoint(self.packet("filtered")["cone_ids"]))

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

    def test_fast_car_can_cross_nearly_a_metre_during_single_delayed_capture(self):
        # The original capture 179 was 191 ms after 178 with the car at 5 m/s.
        first = self.frame(1, [[3.,.2]])
        self.views.detection(first,None)
        self.motion(first)
        second = self.frame(2, [[2.05,.2]])
        self.views.pending[key(second.capture)].dt = .191
        self.views.detection(second,None)
        self.motion(second,delta=(.95,0.,0.))
        self.assertEqual(self.packet('filtered')['status'], 'ok')
        self.assertEqual(self.packet('filtered')['point_count'], 1)
        third = self.frame(3, [[1.10,.2]])
        self.views.detection(third,None)
        self.motion(third,delta=(.95,0.,0.))
        self.assertEqual(self.packet('filtered')['status'], 'discontinuous')

    def test_diagnostics_and_fresh_confirmation_after_invalid_pose(self):
        for seq in (1, 2):
            item = self.frame(seq, [[1.1, .3]])
            self.motion(item)
            self.views.detection(item, None)
        previous_ids = self.packet("filtered")["cone_ids"]
        self.assertTrue(previous_ids)
        item = self.frame(3, [[1.1, .3]])
        self.views.detection(item, None)
        self.motion(item, valid=False)
        lost = self.packet("filtered")
        self.assertEqual(lost["status"], "tracking_lost")
        self.assertIsNone(lost["vio_delta"])
        self.assertEqual(self.packet("raw")["point_count"], 1)
        self.assertFalse(lost["points"])
        for seq in (4, 5):
            item = self.frame(seq, [[1.05, .3]])
            self.motion(item, delta=(.01, 0., 0.))
            self.views.detection(item, None)
            recovered = self.packet("filtered")
            self.assertEqual(recovered["vio_delta"], [.01, 0., 0.])
            self.assertEqual(len(recovered["points"]), seq - 4)
        self.assertTrue(set(previous_ids).isdisjoint(recovered["cone_ids"]))

    def test_missed_and_expired_source_never_reuse_old_cone_estimates(self):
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
