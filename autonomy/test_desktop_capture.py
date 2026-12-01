# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Desktop adapter capture semantics using known native responses."""
import unittest
from types import SimpleNamespace

import test_inertial_odometry as inertial


class DesktopCapture(unittest.TestCase):
    def setUp(self):
        native = inertial.InertialContract()
        native.setUp()
        self.vo, self.tracker, self.image = native.vo, native.tracker, native.img

    def capture(self, seq, milliseconds, gravity=None, generation='first'):
        self.tracker.get_last_gravity.return_value = gravity
        stamp = milliseconds * 1_000_000
        return self.vo.update(self.image, self.image, stamp, inertial.samples(stamp, stamp),
                              capture_sequence=seq, camera_generation=generation, clock_domain='isaac')

    def test_native_event_survives_dropped_exposure_without_moving_g(self):
        self.assertEqual(self.capture(9, 5)['gravity_state'], 'unavailable')
        first = self.capture(10, 10, [0, 0, 9.8])
        self.assertEqual(first['first_gravity_sequence'], 10)
        later = self.capture(12, 15, [0, 0, 9.8])
        self.assertEqual(later['first_gravity_sequence'], 10)
        self.assertFalse(later['valid'])
        self.assertTrue(self.capture(13, 20, [0, 0, 9.8])['valid'])
        with self.assertRaisesRegex(ValueError, 'sequence'):
            self.capture(11, 25)

    def test_clock_restart_and_native_loss_open_new_gravity_epochs(self):
        first = self.capture(20, 50, [0, 0, 9.8])
        track = self.tracker.track.side_effect
        self.tracker.track.side_effect = lambda stamp, images: (SimpleNamespace(timestamp_ns=stamp, world_from_rig=None), None)
        lost = self.capture(21, 55)
        self.assertFalse(lost['valid'])
        self.tracker.track.side_effect = track
        anchor = self.capture(22, 60)
        self.assertGreater(anchor['tracking_epoch'], first['tracking_epoch'])
        self.assertIsNone(anchor['first_gravity_sequence'])
        self.assertEqual(self.capture(23, 65, [0, 0, 9.8])['first_gravity_sequence'], 23)
        new = self.capture(1, 5, [0, 0, 9.8], generation='second')
        self.assertFalse(new['valid'])
        self.assertGreater(new['tracking_epoch'], anchor['tracking_epoch'])
        self.assertEqual(new['first_gravity_sequence'], 1)

    def test_failed_native_query_leaves_first_gravity_unresolved(self):
        self.tracker.get_last_gravity.side_effect = RuntimeError('telemetry unavailable')
        self.assertEqual(self.capture(1, 5)['gravity_state'], 'unknown')
        self.tracker.get_last_gravity.side_effect = None
        available = self.capture(2, 10, [0, 0, 9.8])
        self.assertEqual(available['gravity_state'], 'available')
        self.assertIsNone(available['first_gravity_sequence'])
