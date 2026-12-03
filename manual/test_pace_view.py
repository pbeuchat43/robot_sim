# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Drive both pace-car links through the real GTK controls and command channel."""
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from view import Driver, GLib, Gtk, STALE_NS


@unittest.skipUnless(Gtk.init_check()[0], 'requires a GTK display')
class PaceControls(unittest.TestCase):
    def make_driver(self, *, pace=True, pipeline='filtered'):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        path = Path(tmp.name)
        args = SimpleNamespace(pipeline=pipeline, view='camera', ipc=path, run=path, grip=.8,
                               max_speed=5., demo=False, no_pace_car=not pace)
        driver = Driver(args)
        def close():
            GLib.source_remove(driver.timer)
            # Gtk.main_quit in Driver.close expects to run within a main loop.
            GLib.idle_add(lambda: (driver.win.destroy(), False)[1])
            Gtk.main()
        self.addCleanup(close)
        return driver

    def packet(self, driver):
        driver.send(1, .25, .1)
        return json.loads((driver.args.ipc/'command.json').read_text())

    def find(self, driver, name):
        stack = [driver.win]
        while stack:
            w = stack.pop()
            if isinstance(w, (Gtk.Scale, Gtk.Button)) and w.get_accessible().get_name() == name:
                return w
            if isinstance(w, Gtk.Container):
                stack.extend(w.get_children())
        return None

    def test_keyboard_brake_keeps_control_with_gamepad_throttle_held_after_takeover(self):
        d = self.make_driver()
        pad = SimpleNamespace(cycle_pressed=False, sample=lambda active:(1.,0.,False))
        with patch.object(d.win, 'is_active', return_value=True), patch.object(d, 'pad', pad):
            d.auto_button.set_active(True)
            d.keys.add('space')
            now = time.monotonic_ns()
            d.commands(now)
            self.assertFalse(d.autonomous)
            d.commands(now+16_000_000)
            command = json.loads((d.args.ipc/'command.json').read_text())
            self.assertEqual(command['speed_m_per_s'], 0.)
            d.keys.discard('space')
            d.commands(now+32_000_000)
            self.assertEqual(json.loads((d.args.ipc/'command.json').read_text())['speed_m_per_s'], 5.)

    def test_odometry_switch_clears_old_overlays_and_preserves_manual_input(self):
        d = self.make_driver()
        self.assertTrue(d.odometry_buttons['vio'].get_active())
        d.buttons['filtered'].set_active(True)
        d.layers['path'].set_active(True)
        now = time.monotonic_ns()
        sample = dict(sequence=1, acquisition_ns=now, status='ok', points=[[1.,0.]], max_age_ns=250_000_000,
                      policy=dict(fresh=True, path=[[0.,0.],[1.,0.]]))
        path = d.args.ipc/'filtered.json'
        path.write_text(json.dumps(sample))
        d.refresh(now)
        self.assertIsNotNone(d.image.policy)
        with patch.object(d.win, 'is_active', return_value=True):
            d.keys.add('w')
            for generation, mode in enumerate(('vo','off','vio'), 1):
                d.odometry_buttons[mode].set_active(True)
                p = json.loads((d.args.ipc/'command.json').read_text())
                self.assertEqual((p['odometry_mode'],p['odometry_epoch'],p['policy_reset_id']), (mode,generation,generation))
                self.assertEqual(p['speed_m_per_s'], 5.)
                self.assertTrue(d.layers['path'].get_active())
                self.assertIsNone(d.image.policy)
            # A delayed VIO exposure from the first selection must still be ignored.
            path.write_text(json.dumps(dict(sample, sequence=2)))
            d.refresh(now)
            self.assertIsNone(d.image.policy)

    def test_detector_only_pipeline_shows_odometry_off(self):
        d = self.make_driver(pipeline='raw')
        self.assertTrue(d.odometry_buttons['off'].get_active())
        self.assertFalse(d.odometry_buttons['vio'].is_sensitive())
        self.assertEqual(self.packet(d)['odometry_mode'], 'off')

    def test_pickup_tracks_renderer_phases_and_requires_a_grounded_autonomous_capture(self):
        d = self.make_driver()
        command = d.args.ipc/'command.json'
        pose = d.args.ipc/'pose.json'
        with patch.object(d.win, 'is_active', return_value=True):
            d.auto_button.set_active(True)
            epoch = d.authority_epoch
            d.pickup_button.clicked()
            d.request_pickup(None)
            p = json.loads(command.read_text())
            self.assertEqual((p['pickup_id'], p['speed_m_per_s'], d.pickup_phase), (1, 0., 'pending'))
            self.assertFalse(d.pickup_button.is_sensitive())
            self.assertEqual((d.authority_epoch, d.policy_reset_id, d.reset_car_id), (epoch, 0, 0))
            marker = dict(manual_reset_epoch=0, pickup_phase='carry', pickup_release_ns=0, pan_command=.2)
            pose.write_text(json.dumps(dict(marker, pickup_id=0)))
            d.check_pickup()
            self.assertEqual(d.pickup_phase, 'pending')
            pose.write_text(json.dumps(dict(marker, pickup_id=1)))
            d.check_pickup()
            self.assertEqual(d.pickup_phase, 'carry')
            release = time.monotonic_ns()
            pose.write_text(json.dumps(dict(marker, pickup_id=1, pickup_phase=None, pickup_release_ns=release)))
            d.check_pickup()
            self.assertTrue(d.pickup_button.is_sensitive())
            self.assertTrue(d.autonomous)
            self.assertEqual(d.pan.get_value(), 12.)
            policy = dict(fresh=True, motion_valid=True, command=dict(speed_m_per_s=.6, steering_rad=.1))
            packet = dict(policy=policy, autonomous=True, authority_epoch=epoch, manual_reset_epoch=0, max_age_ns=100_000_000)
            for seq, (acquired, expected_speed) in enumerate(((release-1, 0.), (release+1, .6)), 1):
                (d.args.ipc/'filtered.json').write_text(json.dumps(dict(packet, sequence=seq, acquisition_ns=acquired)))
                d.commands(release+10)
                p = json.loads(command.read_text())
                self.assertEqual(p['speed_m_per_s'], expected_speed)
                self.assertEqual(p['policy_acquisition_ns'], acquired if expected_speed else 0)

    def test_track_ack_keeps_window_settings_and_rejects_older_replies(self):
        d = self.make_driver()
        d.grip.set_value(.4)
        d.observer['observer_height_m'].set_value(3.2)
        d.layers['path'].set_active(True)
        d.odometry_buttons['off'].set_active(True)
        d.buttons['external'].set_active(True)
        d.auto_button.set_active(True)
        window = d.win.get_window()
        with patch.object(d.win, 'is_active', return_value=True):
            d.load_course('random-27')
        request = json.loads((d.args.ipc/'course-request.json').read_text())
        self.assertEqual((request['course'],request['reset_car_id']), ('random-27',1))
        self.assertEqual(d.reset_car_id,0)
        self.assertTrue(d.autonomous)
        self.assertEqual(self.packet(d)['speed_m_per_s'],0.)
        path = d.args.ipc/'course-result.json'
        ack = dict(request, success=True, acquisition_ns=time.monotonic_ns())
        path.write_text(json.dumps(dict(ack, request_id=request['request_id']-1)))
        d.check_course()
        self.assertTrue(d.switching_course)
        path.write_text(json.dumps(ack))
        d.check_course()
        self.assertFalse(d.switching_course)
        self.assertEqual((d.course,d.track_choices.get_selected_row().course,d.reset_car_id),('random-27','random-27',1))
        self.assertEqual(d.win.get_window(),window)
        self.assertTrue(d.autonomous and d.layers['path'].get_active())
        self.assertEqual((d.view,d.odometry_mode,d.grip.get_value(),d.observer['observer_height_m'].get_value()),
                         ('external','off',.4,3.2))
        d.load_course('circuit')
        retry = json.loads((d.args.ipc/'course-request.json').read_text())
        path.write_text(json.dumps(dict(retry, success=False, error='failed to load')))
        d.check_course()
        self.assertEqual((d.course,d.reset_car_id),('random-27',1))
        self.assertTrue(d.track_actions.get_sensitive())

    def test_cone_rows_apply_on_load_and_random_tracks_keep_the_selection(self):
        d = self.make_driver()
        request = d.args.ipc/'course-request.json'
        result = d.args.ipc/'course-result.json'
        both = self.find(d, 'Both')
        self.assertIsNotNone(both)
        self.assertTrue(both.get_active())
        left = self.find(d, 'Left only')
        right = self.find(d, 'Right only')
        with patch.object(d.win, 'is_active', return_value=True):
            d.auto_button.set_active(True)
            left.clicked()
            self.assertFalse(request.exists())
            self.assertEqual(d.cone_rows, 'both')
            self.assertFalse(left.get_can_focus())
            self.assertTrue(d.autonomous)
            self.find(d, 'Load track').clicked()
            selected = json.loads(request.read_text())
            self.assertEqual((selected['course'], selected['cone_rows']), ('technical-scaled', 'left'))
            self.assertEqual(self.packet(d)['speed_m_per_s'], 0.)
            ack = dict(selected, acquisition_ns=time.monotonic_ns(), success=True)
            result.write_text(json.dumps(dict(ack, cone_rows='right')))
            d.check_course()
            self.assertTrue(d.switching_course)
            result.write_text(json.dumps(ack))
            d.check_course()
            self.assertEqual(d.cone_rows, 'left')
            self.assertIn('left', d.track_label.get_text().lower())

            with patch('view.secrets.randbits', return_value=42):
                self.find(d, 'Random track').clicked()
            selected = json.loads(request.read_text())
            self.assertEqual((selected['course'], selected['cone_rows']), ('random-42', 'left'))
            result.write_text(json.dumps(dict(selected, acquisition_ns=time.monotonic_ns(), success=True)))
            d.check_course()
            right.clicked()
            self.find(d, 'Load track').clicked()
            selected = json.loads(request.read_text())
            self.assertEqual((selected['course'], selected['cone_rows']), ('random-42', 'right'))
            result.write_text(json.dumps(dict(selected, success=False, error='scene unavailable')))
            d.check_course()
            self.assertEqual((d.course, d.cone_rows), ('random-42', 'left'))
            self.assertTrue(left.get_active())
            self.assertIn('left', d.track_label.get_text().lower())

            both.clicked()
            self.find(d, 'Load track').clicked()
            selected = json.loads(request.read_text())
            self.assertEqual(selected.pop('cone_rows'), 'both')
            # Older renderer acknowledgements implicitly report the original two-row layout.
            result.write_text(json.dumps(dict(selected, acquisition_ns=time.monotonic_ns(), success=True)))
            d.check_course()
            self.assertEqual((d.course, d.cone_rows), ('random-42', 'both'))
            self.assertTrue(d.autonomous)

    def test_layer_clears_at_detector_expiry_on_an_unchanged_frame(self):
        d = self.make_driver()
        d.buttons['filtered'].set_active(True)
        d.layers['path'].set_active(True)
        now = time.monotonic_ns()
        sample = dict(sequence=3, acquisition_ns=now, status='ok', points=[[1.,0.]], max_age_ns=10_000_000,
                      policy=dict(fresh=True, path=[[0.,0.],[1.,0.]]))
        (d.args.ipc/'filtered.json').write_text(json.dumps(sample))
        d.refresh(now)
        self.assertIsNotNone(d.image.policy)
        d.refresh(now+11_000_000)
        self.assertIsNone(d.image.policy)
        self.assertFalse(d.stale)

    def test_new_filtered_tracking_loss_immediately_clears_a_preceding_matched_path(self):
        d = self.make_driver()
        d.buttons['filtered'].set_active(True)
        d.layers['path'].set_active(True)
        now = time.monotonic_ns()
        path = d.args.ipc/'filtered.json'
        sample = dict(sequence=3, acquisition_ns=now, status='ok', points=[[1.,0.]], max_age_ns=100_000_000,
                      policy=dict(fresh=True, path=[[0.,0.],[1.,0.]]))
        path.write_text(json.dumps(sample))
        d.refresh(now)
        self.assertIsNotNone(d.image.policy)
        path.write_text(json.dumps(dict(sequence=4, acquisition_ns=now+10_000_000,
                                        status='tracking_lost', points=[])))
        d.refresh(now+12_000_000)
        self.assertEqual(d.snapshot['sequence'], 4)
        self.assertIsNone(d.image.policy)

    def test_two_independent_links_hold_their_values_and_relink(self):
        d = self.make_driver()
        speed = self.find(d, 'Pace max speed')
        corner = self.find(d, 'Pace cornering acceleration')
        speed_link = self.find(d, 'Link pace speed to manual max speed')
        corner_link = self.find(d, 'Link pace cornering to manual tire grip')
        self.assertIsNotNone(speed)
        self.assertFalse(speed.get_sensitive())
        self.assertFalse(corner.get_sensitive())
        for widget in (speed, corner, speed_link, corner_link):
            self.assertFalse(widget.get_can_focus())

        start = self.packet(d)
        self.assertEqual(start['pace_speed_m_per_s'], 5.)
        self.assertAlmostEqual(start['pace_corner_accel_m_per_s2'], 7.84)
        d.max_speed.set_value(3.)
        speed_link.set_active(False)
        self.assertEqual(self.packet(d)['pace_speed_m_per_s'], 3.)
        speed.set_value(1.7)
        d.max_speed.set_value(.5)
        d.grip.set_value(.5)
        self.assertEqual(self.packet(d)['pace_speed_m_per_s'], 1.7)
        self.assertAlmostEqual(self.packet(d)['pace_corner_accel_m_per_s2'], 2.56)
        corner_link.set_active(False)
        d.grip.set_value(1.)
        self.assertAlmostEqual(self.packet(d)['pace_corner_accel_m_per_s2'], 2.56)
        speed_link.set_active(True)
        self.assertEqual(self.packet(d)['pace_speed_m_per_s'], .5)
        corner.set_value(.25)
        self.assertAlmostEqual(self.packet(d)['pace_corner_accel_m_per_s2'], 1.3866666667)
        corner_link.set_active(True)
        self.assertIsNone(self.packet(d)['pace_corner_accel_m_per_s2'])
        corner_link.set_active(False)
        d.grip.set_value(.8)
        self.assertIsNone(self.packet(d)['pace_corner_accel_m_per_s2'])
        corner.set_value(0.)
        self.assertAlmostEqual(self.packet(d)['pace_corner_accel_m_per_s2'], .8)

    def test_resets_and_readding_pace_from_a_solo_launch_are_delivered(self):
        d = self.make_driver(pace=False)
        enabled = self.find(d, 'Pace car')
        reset_pace = self.find(d, 'Reset pace car')
        reset_start = self.find(d, 'Reset to start')
        marker = self.find(d, 'Show pace car on cone views')
        self.assertIsNotNone(enabled)
        self.assertFalse(enabled.get_active())
        for w in (enabled, reset_pace, reset_start, marker):
            self.assertFalse(w.get_can_focus())
        self.assertFalse(reset_pace.is_sensitive())
        self.assertFalse(marker.is_sensitive())
        self.assertFalse(marker.get_active())
        def latest():
            return json.loads((d.args.ipc/'command.json').read_text())
        enabled.set_active(True)
        self.assertTrue(latest()['pace_enabled'])
        self.assertTrue(reset_pace.is_sensitive())
        for _ in range(2):
            reset_pace.clicked()
        reset_start.clicked()
        p = latest()
        self.assertEqual((p['reset_car_id'], p['reset_pace_id']), (1, 3))
        enabled.set_active(False)
        self.assertFalse(latest()['pace_enabled'])
        enabled.set_active(True)
        self.assertEqual(latest()['reset_pace_id'], 4)

    def test_marker_uses_displayed_frame_and_updates_on_a_toggle_in_both_cone_views(self):
        d = self.make_driver()
        marker = self.find(d, 'Show pace car on cone views')
        self.assertIsNotNone(marker)
        enabled = self.find(d, 'Pace car')
        for view in ('raw','filtered'):
            d.buttons[view].set_active(True)
            path = d.args.ipc/(view+'.json')
            now = time.monotonic_ns()
            snap = dict(sequence=10, acquisition_ns=now, status='ok', points=[[3.,-1.]],
                        pace_reference=dict(xy=[2.,1.],yaw_rad=math.pi/2), manual_reset_epoch=0,
                        pace_reset_epoch=d.reset_pace_id)
            path.write_text(json.dumps(snap))
            d.refresh(now)
            def pixels():
                return bytes(d.image.get_pixbuf().get_pixels())
            clean = pixels()
            marker.set_active(True)
            drawn = pixels()
            self.assertNotEqual(clean, drawn)
            u,v = d.plot.pace_pixel(snap['pace_reference'])
            index = (round(v)*d.plot.size[0] + round(u)-12)*3  # arrow points left
            self.assertNotEqual(clean[index:index+3],drawn[index:index+3])
            marker.set_active(False)
            self.assertEqual(clean,pixels())
            marker.set_active(True)
            enabled.set_active(False)
            self.assertEqual(clean,pixels())
            enabled.set_active(True)
            self.assertEqual(clean,pixels())  # Last snapshot predates the add.
            snap.update(sequence=11, pace_reset_epoch=d.reset_pace_id)
            path.write_text(json.dumps(snap))
            d.refresh(now)
            self.assertEqual(drawn,pixels())
            d.refresh(now+STALE_NS+1)
            self.assertEqual(bytes(d.plot.draw([],[]).get_pixels()), pixels())
            marker.set_active(False)

    def test_reset_to_start_clears_a_delayed_pre_reset_cone_packet(self):
        d = self.make_driver()
        d.buttons['filtered'].set_active(True)
        self.find(d,'Show pace car on cone views').set_active(True)
        path = d.args.ipc/'filtered.json'
        now = time.monotonic_ns()
        sample = dict(sequence=19, acquisition_ns=now, status='ok', points=[[2.,.1]],
                      pace_reference=dict(xy=[2.,0.], yaw_rad=0.), manual_reset_epoch=0, pace_reset_epoch=0)
        path.write_text(json.dumps(sample))
        d.refresh(now)
        empty = bytes(d.plot.draw([],[]).get_pixels())
        drawn = bytes(d.image.get_pixbuf().get_pixels())
        self.assertNotEqual(drawn,empty)
        self.find(d,'Reset to start').clicked()
        self.assertEqual(bytes(d.image.get_pixbuf().get_pixels()),empty)
        sample['sequence'] += 1
        path.write_text(json.dumps(sample))
        d.refresh(now)
        self.assertEqual(bytes(d.image.get_pixbuf().get_pixels()),empty)
        sample.update(sequence=21, manual_reset_epoch=1)
        path.write_text(json.dumps(sample))
        d.refresh(now)
        self.assertEqual(bytes(d.image.get_pixbuf().get_pixels()),drawn)


if __name__ == '__main__':
    unittest.main()
