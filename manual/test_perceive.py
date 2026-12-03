# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
import io
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from perceive import CaptureOdometry, LiveViews, key
from policy_view import CaptureRig, Exposure
from camera_setup import FRAMES, grid, load_profile


class CheckIdentity:
    def check_result(self, frame, result):
        assert frame.capture == result.capture


class LiveConeViews(unittest.TestCase):
    def setUp(self):
        self.tmp = TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.ipc = Path(self.tmp.name)
        self.sensor_stamp = 1_000_000_000
        self.views = LiveViews(self.ipc, io.StringIO(), True, CheckIdentity(),
                               lambda result, frame, transform: result.points)

    def frame(self, seq, points, max_age_ns=500_000_000, *, rgb_transform=None, interval_ns=33_333_333, **display):
        now = time.monotonic_ns()
        ref = SimpleNamespace(source_id="sim", generation="generation", stream_id="rgbd",
                              sequence=seq, acquisition_ns=now)
        self.sensor_stamp += interval_ns
        stamp = self.sensor_stamp
        samples = [dict(timestamp_ns=t, angular_velocity_rad_per_s=[0., 0., 0.])
                   for t in range(stamp - interval_ns + 5_000_000, stamp + 1, 5_000_000)]
        meta = dict(dt_s=interval_ns * 1e-9, stereo_timestamp_ns=stamp, autonomous=False, authority_epoch=0,
                    width=640, height=480, fx=520., fy=520., cx=320., cy=240.,
                    imu_calibration=dict(base_from_imu=np.eye(4).tolist(), rate_hz=200.),
                    issued_drive_command=dict(speed_m_per_s=0., steering_rad=0.))
        meta.update(display)
        optics = Exposure(np.eye(4) if rgb_transform is None else rgb_transform, np.eye(4), 0., 0., samples)
        self.reset_odometry = self.views.register(SimpleNamespace(capture=ref), meta, optics)
        return SimpleNamespace(capture=ref, points=points, completed_ns=now, max_frame_age_ns=max_age_ns)

    def motion(self, result, valid=True, delta=(0., 0., 0.)):
        self.views.motion(key(result.capture),
                          dict(valid=valid, delta=delta, reason="tracked" if valid else "tracking_lost",
                               backend="nvidia_cuvslam_stereo_inertial", imu={"registered_count": 8},
                               image_timestamp_ns=result.capture.acquisition_ns))

    def packet(self, kind):
        return json.loads((self.ipc / (kind + ".json")).read_text())

    def test_filtered_packet_carries_actual_policy_gates_and_interlocked_command(self):
        points = [[x, y] for x in (.6, 1.3, 2.) for y in (-.6, .6)]
        for seq in (1, 2, 3):
            item = self.frame(seq, points, authority_epoch=2, autonomous=True)
            self.motion(item)
            self.views.detection(item)
        packet = self.packet("filtered")
        policy = packet["policy"]
        self.assertEqual((packet["generation"], packet["authority_epoch"], packet["autonomous"]),
                         ("generation", 2, True))
        self.assertEqual(packet["max_age_ns"], item.max_frame_age_ns)
        self.assertEqual((policy["path_mode"], policy["state"]), ("bilateral_delaunay", "driving"))
        self.assertTrue(policy["edges"] and policy["gates"] and policy["target"])
        for gate, midpoint in zip(policy["gates"], policy["path"][1:], strict=True):
            np.testing.assert_allclose(np.mean(gate, axis=0), midpoint)
            self.assertTrue(gate in policy["edges"] or gate[::-1] in policy["edges"])
        self.assertGreater(policy["command"]["speed_m_per_s"], 0.)
        self.assertIn("pan_command", policy["command"])
        self.assertTrue(policy["fresh"])
        stale = self.frame(4, points, max_age_ns=0)
        self.motion(stale)
        self.views.detection(stale)
        policy = self.packet("filtered")["policy"]
        self.assertFalse(policy["fresh"])
        self.assertEqual(policy["command"]["speed_m_per_s"], 0.)

    def test_shadow_uses_applied_wheel_targets_and_keeps_exposure_extrinsics(self):
        points = [[x, y] for x in (.6, 1.3, 2.) for y in (-.6, .6)]
        first_transform = np.eye(4)
        first_transform[1, 3] = .04
        first = self.frame(1, points, rgb_transform=first_transform)
        self.motion(first)
        second = self.frame(2, points)
        self.views.detection(first)
        self.assertEqual(self.packet("raw")["projection"]["base_from_camera"], first_transform.tolist())
        self.assertEqual(self.packet("filtered")["projection"]["base_from_camera"], first_transform.tolist())
        self.motion(second)
        self.views.detection(second)
        # The advisor has selected 1 m/s but the operator's wheels were at rest.
        self.assertGreater(self.packet("filtered")["policy"]["command"]["speed_m_per_s"], 0.)
        third = self.frame(3, points, issued_drive_command=dict(speed_m_per_s=.13, steering_rad=.04))
        self.motion(third)
        self.views.detection(third)
        packet = self.packet("filtered")
        self.assertFalse(packet["autonomous"])
        self.assertEqual(packet["policy"]["prior_command"], [.13, .04])

    def test_switching_modes_retires_pending_results_and_runs_policy_in_all_three(self):
        points = [[x, y] for x in (.6, 1.3, 2.) for y in (-.6, .6)]
        sequence = 0
        for epoch, mode in enumerate(("vio", "off", "vo", "vio")):
            settings = dict(odometry_mode=mode, odometry_epoch=epoch, policy_reset_id=epoch)
            for phase in range(3):
                sequence += 1
                item = self.frame(sequence, points, **settings,
                                  issued_drive_command=dict(speed_m_per_s=-1., steering_rad=0.))
                if phase == 0 and epoch:
                    self.views.detection(delayed)
                    self.assertEqual(self.packet("raw")["sequence"], sequence - 2)
                if mode == "off":
                    self.views.motion(key(item.capture), dict(valid=False, reason="odometry_disabled",
                                                             delta=None, backend="disabled"))
                else:
                    self.motion(item)
                self.views.detection(item)
                packet = self.packet("filtered")
                self.assertEqual((packet["odometry_mode"], packet["odometry_epoch"]), (mode, epoch))
                self.assertEqual(self.packet("raw")["odometry_mode"], mode)
                if phase == 0:
                    self.assertEqual(packet["points"], points if mode == "off" else [])
            self.assertTrue(packet["points"])
            self.assertTrue(packet["policy"]["path"] and packet["policy"]["edges"])
            self.assertGreater(packet["policy"]["command"]["speed_m_per_s"], 0.)
            if mode == "off":
                self.assertEqual((packet["status"], packet["imu_count"], packet["vio_delta"]), ("ok", 0, None))
                self.assertFalse(packet["policy"]["motion_valid"])
            sequence += 1
            delayed = self.frame(sequence, points, **settings)

    def test_off_shows_only_current_exposure_and_holds_stale_commands(self):
        points = [[x, y] for x in (.6, 1.3, 2.) for y in (-.6, .6)]
        def step(seq, detections, max_age_ns=500_000_000):
            item = self.frame(seq, detections, max_age_ns, odometry_mode="off", odometry_epoch=1,
                              issued_drive_command=dict(speed_m_per_s=2., steering_rad=.1))
            self.views.motion(key(item.capture), dict(valid=False, delta=None, reason="odometry_disabled", backend="disabled"))
            self.views.detection(item)
            return self.packet("filtered")
        first = step(1, points)
        self.assertEqual(len(first["points"]), len(points))
        current = step(2, points)
        self.assertEqual(current["points"], first["points"])
        self.assertFalse(set(current["cone_ids"]) & set(first["cone_ids"]))
        self.assertFalse(any(current["predicted"]))
        self.assertGreater(current["policy"]["command"]["speed_m_per_s"], 0.)
        unseen = step(3, [])
        self.assertEqual(unseen["points"], [])
        self.assertEqual(unseen["policy"]["command"]["speed_m_per_s"], 0.)
        expired = step(4, points, max_age_ns=0)
        self.assertEqual(expired["status"], "stale")
        self.assertEqual(expired["points"], [])
        self.assertFalse(expired["policy"]["fresh"])
        self.assertEqual(expired["policy"]["command"]["speed_m_per_s"], 0.)

    def test_skipped_mode_changes_restart_odometry_even_when_final_selector_is_the_same(self):
        first = self.frame(1, [[1., .4]])
        self.motion(first)
        self.views.detection(first)
        second = self.frame(2, [[1., .4]], odometry_mode="vio", odometry_epoch=2, policy_reset_id=2)
        self.motion(second)
        self.views.detection(second)
        self.assertTrue(self.reset_odometry)
        self.assertEqual(self.packet("filtered")["points"], [])
        self.assertEqual(self.packet("filtered")["policy"]["motion_reason"], "awaiting_anchor")

    def test_vo_receives_no_imu_and_off_runs_no_native_tracker(self):
        rig = SimpleNamespace(stereo=dict(fx=1., fy=1., cx=0., cy=0.), stereo_geometry={})
        meta = dict(sequence=14, stereo_timestamp_ns=1000, generation="g",
                    imu_samples=[{"timestamp_ns":999}], imu_calibration={"rate_hz":200.})
        optics = Exposure(np.eye(4), np.eye(4), 0., 0., ())
        odometry = CaptureOdometry(rig, self.views.cone_estimator.accepts_delta)
        with patch("perceive.StereoVO") as native:
            def update(mode, restart):
                return odometry.update(meta, mode, None, None, optics, restart=restart)
            update("vio", False)
            self.assertTrue(native.call_args.kwargs["inertial"])
            self.assertEqual(native.return_value.update.call_args.kwargs["imu_samples"], meta["imu_samples"])
            update("vo", True)
            self.assertFalse(native.call_args.kwargs["inertial"])
            self.assertIsNone(native.return_value.update.call_args.kwargs["imu_samples"])
            self.assertEqual(update("off", True)["reason"], "odometry_disabled")
            self.assertEqual(native.call_count, 2)
            self.assertEqual(native.return_value.update.call_count, 2)
            update("vio", True)
            self.assertEqual(native.call_count, 3)
            self.assertTrue(native.call_args.kwargs["inertial"])

    def test_delayed_projection_uses_detector_source_optics_after_next_exposure(self):
        self.views.project = lambda result, frame, transform: [[1., float(transform[1, 3])]]
        first_transform = np.eye(4)
        first_transform[1, 3] = .04
        first = self.frame(1, [], rgb_transform=first_transform)
        self.motion(first)
        second = self.frame(2, [])
        self.views.detection(first)
        self.assertEqual(self.packet("raw")["points"], [[1., .04]])
        self.motion(second)
        self.views.detection(second)
        self.assertEqual(self.packet("raw")["points"], [[1., 0.]])

    def test_wall_clock_exposure_intervals_preserve_tracking_across_authority_changes(self):
        points = [[x, y] for x in (.6, 1.3, 2.) for y in (-.6, .6)]
        # Observed in the interactive GPU run during startup.
        for seq, dt in enumerate((33_333_333, 53_228_566, 151_188_827, 53_876_708), 1):
            item = self.frame(seq, points, interval_ns=dt, authority_epoch=int(seq >= 3), autonomous=seq >= 3)
            self.motion(item)
            self.views.detection(item)
        policy = self.packet("filtered")["policy"]
        self.assertEqual((policy["motion_reason"], policy["state"]), ("consistent_native", "driving"))
        # A sensor clock that really skipped 1.5 s still holds the wheels.
        gap = self.frame(5, points, interval_ns=1_500_000_000)
        self.motion(gap)
        self.views.detection(gap)
        policy = self.packet("filtered")["policy"]
        self.assertEqual((policy["motion_reason"], policy["command"]["speed_m_per_s"]),
                         ("discontinuous_sensor_clock", 0.))

    def test_latched_policy_rearms_only_on_new_autonomous_authority(self):
        points = [[x, y] for x in (.6, 1.3, 2.) for y in (-.6, .6)]
        def step(seq, epoch, auto, dt=33_333_333):
            item = self.frame(seq, points, interval_ns=dt, autonomous=auto, authority_epoch=epoch)
            self.motion(item)
            self.views.detection(item)
            return self.packet("filtered")["policy"]
        step(1, 1, True)
        self.assertEqual(step(2, 1, True)["state"], "driving")
        self.assertEqual(step(3, 1, True, 1_500_000_000)["motion_reason"], "discontinuous_sensor_clock")
        self.assertEqual(step(4, 1, True)["motion_reason"], "manual_restart_required")
        self.assertEqual(step(5, 2, False)["motion_reason"], "manual_restart_required")
        self.assertEqual(step(6, 3, True)["motion_reason"], "awaiting_anchor")
        self.assertEqual(step(7, 3, True)["state"], "driving")

    def test_manual_policy_restart_discards_delayed_decision_and_preserves_manual_map(self):
        points = [[x, y] for x in (.6, 1.3, 2.) for y in (-.6, .6)]
        for seq in (1, 2):
            item = self.frame(seq, points)
            self.motion(item)
            self.views.detection(item)
        ids = self.packet("filtered")["cone_ids"]
        delayed = self.frame(3, points)
        self.motion(delayed)
        restart = self.frame(4, points, policy_reset_id=1)
        self.views.detection(delayed)
        self.assertEqual(self.packet("raw")["sequence"], 2)
        self.motion(restart)
        self.views.detection(restart)
        packet = self.packet("filtered")
        self.assertEqual(packet["policy"]["motion_reason"], "awaiting_anchor")
        self.assertEqual(packet["cone_ids"], ids)
        self.assertTrue(ids)
        self.assertEqual((packet["policy_reset_id"], self.packet("raw")["policy_reset_id"]), (1, 1))
        resumed = self.frame(5, points, policy_reset_id=1)
        self.motion(resumed)
        self.views.detection(resumed)
        self.assertEqual(self.packet("filtered")["policy"]["state"], "driving")

    def test_d455_exposure_projects_from_rgb_and_moves_both_real_extrinsics(self):
        profile = load_profile("d455")
        meta = dict(grid(profile.rgb), camera_model="d455", optical_frame=FRAMES["rgb"],
                    stereo_left=grid(profile.left), stereo_right=grid(profile.right),
                    stereo_baseline_m=profile.baseline_m, pan_commands=[], stereo_timestamp_ns=1_000_000_000)
        mount = dict(translation_m=[0., 0., 0.], rotation_rpy_rad=[0., 0., 0.])
        rig = CaptureRig(meta, mount)
        first = rig.exposure(meta)
        np.testing.assert_allclose(first.base_from_rgb, profile.rgb.mount_from_optical)
        np.testing.assert_allclose(first.base_from_left, profile.left.mount_from_optical)
        self.assertFalse(np.allclose(first.base_from_left, first.base_from_rgb))
        second = rig.exposure(dict(meta, stereo_timestamp_ns=2_000_000_000,
                                   pan_commands=[dict(timestamp_ns=1_100_000_000, pan_command=.5)]))
        self.assertGreater(second.pan_rad, 0.)
        self.assertFalse(np.allclose(first.base_from_left, second.base_from_left))
        np.testing.assert_allclose(np.linalg.inv(first.base_from_left) @ first.base_from_rgb,
                                   np.linalg.inv(second.base_from_left) @ second.base_from_rgb, atol=1e-12)

    def test_pace_reference_follows_its_capture_and_never_enters_cone_estimates(self):
        ref = dict(xy=[2., .4], yaw_rad=.3)
        first = self.frame(1, [], pace_reference=ref, pace_reset_epoch=1)
        second = self.frame(2, [], pace_reference=None, pace_reset_epoch=2)
        for item, expected, epoch in [(first, ref, 1), (second, None, 2)]:
            self.motion(item)
            self.views.detection(item)
            for kind in ("raw", "filtered"):
                packet = self.packet(kind)
                self.assertEqual(packet["pace_reference"], expected)
                self.assertEqual(packet["pace_reset_epoch"], epoch)
                self.assertEqual(packet["point_count"], 0)

    def test_teleport_discards_pending_results_and_starts_fresh_cone_estimates(self):
        for seq in (1, 2):
            item = self.frame(seq, [[1., .4]])
            self.motion(item)
            self.views.detection(item)
        old_ids = self.packet("filtered")["cone_ids"]
        delayed = self.frame(3, [[1., .4]])
        self.motion(delayed)
        fresh = self.frame(4, [[1., .4]], manual_reset_epoch=1)
        self.views.detection(delayed)
        self.assertEqual(self.packet("raw")["sequence"], 2)
        self.views.detection(fresh)
        self.motion(fresh)
        self.assertEqual(self.packet("filtered")["cone_ids"], [])
        next_item = self.frame(5, [[1., .4]], manual_reset_epoch=1)
        self.motion(next_item)
        self.views.detection(next_item)
        for kind in ("raw", "filtered"):
            self.assertEqual(self.packet(kind)["manual_reset_epoch"], 1)
        self.assertEqual(len(self.packet("filtered")["cone_ids"]), 1)
        self.assertTrue(set(old_ids).isdisjoint(self.packet("filtered")["cone_ids"]))

    def test_independent_arrivals_confirm_then_predict(self):
        one = self.frame(1, [[2., 0.]])
        self.views.detection(one)
        self.assertEqual(self.packet("raw")["points"], [[2., 0.]])
        self.assertFalse((self.ipc / "filtered.json").exists())
        self.motion(one)
        self.assertEqual(self.packet("filtered")["points"], [])  # unconfirmed
        two = self.frame(2, [[1.98, 0.]])
        self.motion(two)
        self.assertEqual(self.packet("filtered")["sequence"], 1)
        self.views.detection(two)
        filtered = self.packet("filtered")
        self.assertEqual(filtered["predicted"], [False])
        self.assertGreater(filtered["points"][0][0], 1.98)
        self.assertLess(filtered["points"][0][0], 2.)
        self.assertEqual(filtered["raw_ready_ns"], self.packet("raw")["ready_ns"])
        self.assertGreaterEqual(filtered["ready_ns"], filtered["raw_ready_ns"])
        three = self.frame(3, [])
        self.views.detection(three)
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
            self.views.detection(result)
        self.assertTrue(self.packet("filtered")["points"])
        lost = self.frame(3, [[1., .4]])
        self.motion(lost, False)
        self.assertEqual(self.packet("filtered")["status"], "tracking_lost")
        self.assertEqual(self.packet("filtered")["points"], [])
        self.assertEqual(self.packet("raw")["sequence"], 2)
        self.views.detection(lost)
        self.assertEqual(self.packet("raw")["points"], [[1., .4]])
        self.assertTrue(self.views.drained())

    def test_fast_car_can_cross_nearly_a_metre_during_single_delayed_capture(self):
        # The original capture 179 was 191 ms after 178 with the car at 5 m/s.
        first = self.frame(1, [[3.,.2]])
        self.views.detection(first)
        self.motion(first)
        second = self.frame(2, [[2.05,.2]], interval_ns=191_000_000)
        self.views.detection(second)
        self.motion(second,delta=(.95,0.,0.))
        self.assertEqual(self.packet('filtered')['status'], 'ok')
        self.assertEqual(self.packet('filtered')['point_count'], 1)
        third = self.frame(3, [[1.10,.2]])
        self.views.detection(third)
        self.motion(third,delta=(.95,0.,0.))
        self.assertEqual(self.packet('filtered')['status'], 'discontinuous')

    def test_diagnostics_and_fresh_confirmation_after_invalid_pose(self):
        for seq in (1, 2):
            item = self.frame(seq, [[1.1, .3]])
            self.motion(item)
            self.views.detection(item)
        previous_ids = self.packet("filtered")["cone_ids"]
        self.assertTrue(previous_ids)
        item = self.frame(3, [[1.1, .3]])
        self.views.detection(item)
        self.motion(item, valid=False)
        lost = self.packet("filtered")
        self.assertEqual(lost["status"], "tracking_lost")
        self.assertIsNone(lost["vio_delta"])
        self.assertEqual(self.packet("raw")["point_count"], 1)
        self.assertFalse(lost["points"])
        for seq in (4, 5):
            item = self.frame(seq, [[1.05, .3]])
            self.motion(item, delta=(.01, 0., 0.))
            self.views.detection(item)
            recovered = self.packet("filtered")
            self.assertEqual(recovered["vio_delta"], [.01, 0., 0.])
            self.assertEqual(len(recovered["points"]), seq - 4)
        self.assertTrue(set(previous_ids).isdisjoint(recovered["cone_ids"]))

    def test_missed_and_expired_source_never_reuse_old_cone_estimates(self):
        for seq in (1, 2):
            result = self.frame(seq, [[2., .3]])
            self.motion(result)
            self.views.detection(result)
        missing = self.frame(3, [[2., .3]])
        self.motion(missing)
        newer = self.frame(4, [[2., .3]])
        self.motion(newer)
        self.views.detection(newer)
        self.assertFalse(self.packet("filtered")["points"])
        self.views.detection(missing)
        self.assertEqual(self.packet("raw")["sequence"], 4)
        stale = self.frame(5, [[2., .3]], max_age_ns=0)
        self.motion(stale)
        self.views.detection(stale)
        self.assertEqual(self.packet("raw")["status"], "stale")
        self.assertEqual(self.packet("filtered")["status"], "stale")
        self.assertFalse(self.packet("filtered")["points"])

class RunProvenance(unittest.TestCase):
    def test_filtered_launch_archives_the_profile_passed_to_child_processes(self):
        import hashlib
        from runpy import run_path
        record_policy_profile = run_path(str(Path(__file__).with_name("run.py")))["record_policy_profile"]
        from policy_parameters import PROFILE_ENV
        with TemporaryDirectory() as folder:
            environment = {}
            provenance = record_policy_profile(Path(folder), environment)
            data = Path(environment[PROFILE_ENV]).read_bytes()
            self.assertEqual(hashlib.sha256(data).hexdigest(), provenance["policy_parameters_sha256"])
            self.assertEqual(len(provenance["policy_sha256"]), 64)
