# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""CPU coordinate/continuity regressions and opt-in native RTX stereo tracking."""
from math import cos, radians, sin
import os
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

from odometry import StereoVO, base_from_left_camera, imu_extrinsic_quaternion


class OdometryContract(unittest.TestCase):
    def setUp(self):
        vslam = Mock()
        vslam.get_version.return_value = ("test", 0, 0, 0)
        with patch.dict("sys.modules", {"cuvslam": vslam}):
            self.vo = StereoVO()
        self.image = np.zeros((480, 640), dtype=np.uint8)
        self.tracker = vslam.Tracker.return_value

    def measurement(self, stamp, xyz=(0, 0, 0), quaternion=(0, 0, 0, 1), observations=(25, 20), **rig):
        pose = SimpleNamespace(translation=xyz, rotation=quaternion)
        self.tracker.track.return_value = (SimpleNamespace(timestamp_ns=stamp, world_from_rig=SimpleNamespace(pose=pose)), None)
        self.tracker.get_last_observations.side_effect = lambda i: [0] * observations[i]
        return self.vo.update(self.image, self.image, stamp, **rig)

    def test_stationary_chassis_translated_and_rotated_camera(self):
        from pan_servo import panned_transform

        neutral = base_from_left_camera((.07, -.04, .34), radians(20), .065)
        for stamp, angle in enumerate((-.28, .51, -.78), start=1):
            current = panned_transform(neutral, angle)
            # A static chassis world frame is a valid native tracking origin.
            result = self.measurement(stamp, current[:3, 3], imu_extrinsic_quaternion(current),
                                      base_from_left=current)
            if stamp > 1:
                self.assertTrue(result["valid"])
                np.testing.assert_allclose(result["delta"], 0., atol=1e-9)

    def test_camera_rotation_and_lever_arm_in_steering_delta(self):
        self.assertFalse(self.measurement(1)["valid"])
        # Left camera position in the previous BASE after a turn and translation.
        yaw, pitch = .31, radians(20)
        c, s = cos(yaw), sin(yaw)
        ox, oy = -.080, .0325
        dx = .15 + c*ox - s*oy - ox
        dy = -.02 + s*ox + c*oy - oy
        # Express this translation and the former base's vertical rotation axis
        # in the previous optical coordinate system.
        xyz = (-dy, -sin(pitch)*dx, cos(pitch)*dx)
        half = sin(yaw/2)
        quaternion = (0., -cos(pitch)*half, -sin(pitch)*half, cos(yaw/2))
        out = self.measurement(2, xyz, quaternion, observations=(40, 0))
        self.assertTrue(out["valid"])
        np.testing.assert_allclose(out["delta"], (.15, -.02, yaw), atol=1e-8)

    def test_no_motion_across_lost_or_discontinuous_frames(self):
        self.measurement(11)
        self.assertFalse(self.measurement(12, observations=(0, 0))["valid"])
        self.assertFalse(self.measurement(13, observations=(25, 0))["valid"])
        self.assertFalse(self.measurement(14, xyz=(3, 0, 0))["valid"])
        self.assertTrue(self.measurement(15, xyz=(3, 0, 0))["valid"])
        self.assertFalse(self.measurement(2_000_000_000)["valid"])
        with self.assertRaisesRegex(ValueError, "Non-increasing"):
            self.measurement(2_000_000_000)

    def test_rejected_finite_delta_restarts_then_reanchors_at_new_origin(self):
        # A 0.55 m step might be real over 150 ms, and impossible over 30 ms.
        good_interval = lambda delta, dt: np.hypot(*delta[:2]) <= 5*dt
        api = self.vo.vslam
        with patch.dict("sys.modules", {"cuvslam": api}):
            self.vo = StereoVO(base_from_left=np.eye(4), accepts_delta=good_interval)
        self.measurement(100_000_000)
        self.assertTrue(self.measurement(250_000_000, xyz=(.55,0,0))['valid'])
        fault = self.measurement(280_000_000, xyz=(1.1,0,0))
        self.assertFalse(fault['valid'])
        self.assertEqual(fault['reason'], 'implausible_native_delta')
        self.assertEqual(fault['delta'], [0.,0.,0.])
        self.assertAlmostEqual(fault['rejected_delta'][0], .55)
        anchor = self.measurement(310_000_000, xyz=(28,0,0))
        self.assertFalse(anchor['valid'])
        self.assertTrue(anchor['native_tracker_restarted'])
        self.assertTrue(self.measurement(340_000_000, xyz=(28.1,0,0))['valid'])

    def test_invalid_pose_while_waiting_for_keyframe_does_not_leave_a_poisoned_tracker(self):
        row = self.measurement(10, quaternion=(0.,0.,0.,0.), observations=(24,0))
        self.assertEqual(row['reason'], 'invalid_native_pose')
        self.assertFalse(row['valid'])
        waiting = self.measurement(20, xyz=(8.,0.,0.), observations=(24,0))
        self.assertTrue(waiting['native_tracker_restarted'])
        self.assertEqual(waiting['reason'], 'awaiting_stereo_keyframe')
        self.assertFalse(self.measurement(30, xyz=(8.,0.,0.))['valid'])
        self.assertTrue(self.measurement(40, xyz=(8.,0.,0.), observations=(24,0))['valid'])


@unittest.skipUnless(os.getenv("ROBOT_SIM_TEST_CUVSLAM") == "1", "requires the installed desktop tracker and an RTX GPU")
class NativeStereo(unittest.TestCase):
    def test_metric_image_motion_and_blank_frames(self):
        # This pinhole plane has 19 px stereo disparity. Moving the rig by
        # two image pixels shifts the optical X by baseline * 2 / 19 metres.
        # The estimator receives only grayscale images and acquisition times.
        texture = np.random.default_rng(4).integers(0, 255, (240, 480), dtype=np.uint8)
        texture = texture.repeat(2, axis=0).repeat(2, axis=1)
        vo = StereoVO()
        motion = np.zeros(3)
        for i in range(17):
            x = 2*i
            left, right = texture[:, x:x+640], texture[:, x+19:x+659]
            if i in (12, 13):
                left, right = np.zeros_like(left), np.zeros_like(right)
            row = vo.update(left, right, 1_000_000_000 + i*33_333_333)
            if i == 0 or i in (12, 13, 14):
                self.assertFalse(row["valid"], row)
            else:
                self.assertTrue(row["valid"], row)
            if 1 <= i <= 11:
                motion += row["delta"]
        self.assertAlmostEqual(motion[1], -11 * .065 * 2/19, delta=.006)
        self.assertLess(abs(motion[0]), .009)
        self.assertLess(abs(motion[2]), .005)


if __name__ == "__main__":
    unittest.main()
