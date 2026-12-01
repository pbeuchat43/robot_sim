# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Drive both pace-car links through the real GTK controls and command channel."""
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import time
from types import SimpleNamespace
import unittest

from view import Driver, GLib, Gtk, STALE_NS


@unittest.skipUnless(Gtk.init_check()[0], 'requires a GTK display')
class PaceControls(unittest.TestCase):
    def make_driver(self, *, pace=True):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        path = Path(tmp.name)
        args = SimpleNamespace(pipeline='filtered', view='camera', ipc=path, run=path, grip=.8,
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
            index = (297*640 + 240)*3  # heading left, 12 pixels beyond the marker's center at (252,297)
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
