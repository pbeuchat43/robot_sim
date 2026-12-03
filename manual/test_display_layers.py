# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
import unittest

from display_layers import CaptureHistory, camera_segment, current_policy_command


class PolicyViewTests(unittest.TestCase):
    def test_join_keeps_last_exact_pair_and_expires(self):
        frames = CaptureHistory()
        frames.add_frame(dict(sequence=2, acquisition_ns=200), b'two')
        frames.add_frame(dict(sequence=3, acquisition_ns=300), b'three')
        frames.add_policy(dict(sequence=2, acquisition_ns=201, policy={}))
        self.assertEqual(frames.display(310, 120, True)[1:], (b'three', None))
        packet = dict(sequence=2, acquisition_ns=200, policy={'path': []})
        frames.add_policy(packet)
        self.assertEqual(frames.display(310, 120, True)[1:], (b'two', packet))
        self.assertEqual(frames.display(350, 120, True)[1:], (b'three', None))
        self.assertEqual(frames.display(310, 120, False)[1:], (b'three', None))

    def test_autonomous_requires_own_fresh_capture_even_on_heartbeat(self):
        packet = dict(acquisition_ns=100, authority_epoch=3, autonomous=True, manual_reset_epoch=2,
                      max_age_ns=80, policy=dict(fresh=True, motion_valid=True, command=dict(
                          speed_m_per_s=.8, steering_rad=.1, pan_command=-.5)))
        self.assertEqual(current_policy_command(packet, 150, 3, 2), (.8,.1,-.5,180))
        self.assertIsNone(current_policy_command(packet, 181, 3, 2))
        self.assertIsNone(current_policy_command(packet, 99, 3, 2))
        self.assertIsNone(current_policy_command(packet, 150, 4, 2))
        self.assertIsNone(current_policy_command(packet, 150, 3, 3))
        self.assertIsNone(current_policy_command(packet, 150, 3, 2, policy_reset=1))
        packet['policy']['motion_valid'] = False
        self.assertEqual(current_policy_command(packet, 150, 3, 2), (0.,0.,-.5,180))

    def test_off_can_drive_only_on_a_fresh_decision_from_that_selection(self):
        packet = dict(acquisition_ns=100, authority_epoch=4, autonomous=True, manual_reset_epoch=2,
                      policy_reset_id=3, odometry_mode='off', odometry_epoch=2, max_age_ns=80,
                      policy=dict(fresh=True, motion_valid=False, command=dict(speed_m_per_s=.7, steering_rad=.1)))
        self.assertEqual(current_policy_command(packet, 150, 4, 2, 3, 'off', 2), (.7,.1,None,180))
        for mode, generation, now in (('vio',2,150), ('vo',2,150), ('off',4,150), ('off',2,181)):
            self.assertIsNone(current_policy_command(packet, now, 4, 2, 3, mode, generation))

    def test_ground_projection_uses_optical_axes_and_clips_segments_at_camera(self):
        p = dict(fx=100.,fy=100.,cx=100.,cy=50.,base_from_camera=[
            [0,0,1,0],[-1,0,0,0],[0,-1,0,1],[0,0,0,1]])
        self.assertEqual(camera_segment([2,0],[2,1],p), ((100.,100.),(50.,100.)))
        self.assertIsNone(camera_segment([-1,0],[0,1],p))
        a,b = camera_segment([-1,0],[2,0],p)
        self.assertGreater(a[1],b[1])
