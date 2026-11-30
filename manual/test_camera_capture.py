# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
import unittest
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np

import render


class CameraCaptures(unittest.TestCase):
    def test_views_read_one_rigid_pose_after_two_subframes(self):
        orchestrator = SimpleNamespace(step=Mock())
        rep = SimpleNamespace(orchestrator=orchestrator)
        size = (3, 2)
        pixels = np.arange(24, dtype=np.uint8).reshape(2, 3, 4)
        z = np.ones((2, 3), dtype=np.float32)
        color = SimpleNamespace(get_data=lambda: pixels)
        for depth in (None, SimpleNamespace(get_data=lambda: z)):
            with self.subTest(depth=depth is not None):
                rgb, reported_depth = render.capture_camera(rep, color, depth, size)
                orchestrator.step.assert_called_once_with(rt_subframes=2, delta_time=0., wait_for_render=True)
                orchestrator.step.reset_mock()
                np.testing.assert_array_equal(rgb, pixels[:, :, :3])
                if depth is None:
                    self.assertIsNone(reported_depth)
                else:
                    np.testing.assert_array_equal(reported_depth, z)
