# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""CPU coordinate/continuity regressions and opt-in native RTX stereo tracking."""
from math import cos, radians, sin
import os
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

from odometry import StereoVO


class OdometryContract(unittest.TestCase):
    def setUp(self):
        vslam = Mock()
        vslam.get_version.return_value = ("test", 0, 0, 0)
        with patch.dict("sys.modules", {"cuvslam": vslam}):
            self.vo = StereoVO()
        self.image = np.zeros((480, 640), dtype=np.uint8)
        self.tracker = vslam.Tracker.return_value

    def measurement(self, stamp, xyz=(0, 0, 0), quaternion=(0, 0, 0, 1), observations=(25, 20)):
        pose = SimpleNamespace(translation=xyz, rotation=quaternion)
        self.tracker.track.return_value = (SimpleNamespace(timestamp_ns=stamp, world_from_rig=SimpleNamespace(pose=pose)), None)
        self.tracker.get_last_observations.side_effect = lambda i: [0] * observations[i]
        return self.vo.update(self.image, self.image, stamp)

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
