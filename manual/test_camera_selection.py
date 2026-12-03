# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Exercise camera restart requests through the manual GTK settings and real IPC files."""
import json
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import view
from view import Driver, GLib, Gtk


@unittest.skipUnless(Gtk.init_check()[0], 'requires a GTK display')
class CameraSelection(unittest.TestCase):
    def driver(self, **options):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        folder = Path(tmp.name)
        settings = dict(ipc=folder, run=folder, control=folder/'control', pipeline='filtered', view='camera',
                        max_speed=4., grip=.75, demo=False, no_pace_car=False)
        settings['control'].mkdir()
        with patch.object(view, 'Gamepad', return_value=None):
            driver = Driver(SimpleNamespace(**(settings | options)))

        def close():
            GLib.source_remove(driver.timer)
            GLib.idle_add(lambda: (driver.win.destroy(), False)[1])
            Gtk.main()

        self.addCleanup(close)
        self.assertTrue(hasattr(driver, 'camera_buttons'), 'Cameras needs a camera model selector')
        return driver

    def test_startup_reflects_the_actual_rig_rows_and_odometry(self):
        cases = [
            ({}, 'd455', 'both', 'vio'),
            (dict(pipeline='raw'), 'd455', 'both', 'off'),
            (dict(camera_model='oak-d-pro-ff-97', cone_rows='right', odometry_mode='vo'),
             'oak-d-pro-ff-97', 'right', 'vo'),
        ]
        for options, rig, rows, odometry in cases:
            with self.subTest(**options):
                d = self.driver(**options)
                self.assertEqual(set(d.camera_buttons), {'d455', 'generic', 'oak-d-pro-ff', 'oak-d-pro-ff-97', 'zed-2i'})
                self.assertEqual(list(d.camera_buttons)[-1], 'generic')
                self.assertTrue(d.camera_buttons[rig].get_active())
                self.assertTrue(d.cone_row_buttons[rows].get_active())
                self.assertTrue(d.odometry_buttons[odometry].get_active())
                self.assertFalse(d.start_camera_run.get_sensitive())
                self.assertTrue((d.args.ipc/'view-ready').is_file(), 'first session must acknowledge its safe command')
                self.assertEqual(json.loads((d.args.ipc/'command.json').read_text())['speed_m_per_s'], 0.)

    def test_new_camera_is_explicit_preserves_live_settings_and_stops_the_old_driver(self):
        d = self.driver(course='technical', cone_rows='right', odometry_mode='off')
        d.buttons['external'].set_active(True)
        d.odometry_buttons['vo'].set_active(True)
        d.max_speed.set_value(0.)
        d.grip.set_value(.42)
        d.select_course_row('circuit')
        d.cone_row_buttons['left'].set_active(True)
        d.auto_button.set_active(True)
        d.keys.add('w')
        d.camera_buttons['zed-2i'].set_active(True)
        self.assertIn('RealSense D455', d.win.get_title())
        request = d.args.ipc/'camera-request.json'
        self.assertTrue(d.start_camera_run.get_sensitive())
        self.assertFalse(request.exists())
        d.camera_buttons['d455'].set_active(True)
        self.assertFalse(d.start_camera_run.get_sensitive())
        d.camera_buttons['zed-2i'].set_active(True)
        command = d.args.ipc/'command.json'
        d.send(time.monotonic_ns(), 2., .1, throttle_pressed=True)
        original_write = view.write_json
        stopped_before_request = []

        def write(path, value):
            if path == request:
                stopped_before_request.append(json.loads(command.read_text()))
            original_write(path, value)

        with patch.object(view, 'write_json', side_effect=write):
            d.start_camera_run.clicked()
        self.assertEqual(json.loads(request.read_text()), dict(camera_model='zed-2i', course='technical',
                         cone_rows='right', odometry_mode='vo', view='external', max_speed=0., grip=.42, pace_car=True))
        stop, = stopped_before_request
        self.assertEqual((stop['speed_m_per_s'], stop['steering_rad'], stop['throttle_pressed'],
                          stop['autonomous'], stop['pace_enabled']), (0., 0., False, False, False))
        self.assertFalse(d.closed)
        request.unlink()  # Even after the launcher consumes it, a second click cannot enqueue another run.
        d.start_camera_run.clicked()
        d.load_course('s-bend')
        d.send(time.monotonic_ns(), 3., .2, throttle_pressed=True)
        d.keys.add('w')
        d.tick()
        self.assertFalse(request.exists())
        self.assertFalse((d.args.ipc/'course-request.json').exists())
        self.assertEqual(json.loads(command.read_text()), stop)

    def test_camera_switch_waits_until_pending_course_is_acknowledged(self):
        d = self.driver(no_pace_car=True)
        d.camera_buttons['generic'].set_active(True)
        d.cone_row_buttons['left'].set_active(True)
        d.load_course('s-bend')
        self.assertFalse(d.start_camera_run.is_sensitive())
        d.start_camera_run.clicked()
        self.assertFalse((d.args.ipc/'camera-request.json').exists())
        course = json.loads((d.args.ipc/'course-request.json').read_text())
        view.write_json(d.args.ipc/'course-result.json', dict(course, success=True, acquisition_ns=time.monotonic_ns()))
        d.check_course()
        self.assertTrue(d.start_camera_run.is_sensitive())
        d.start_camera_run.clicked()
        result = json.loads((d.args.ipc/'camera-request.json').read_text())
        self.assertEqual((result['course'], result['cone_rows'], result['camera_model'], result['pace_car']),
                         ('s-bend', 'left', 'generic', False))

    def test_failed_handoff_exits_the_stopped_session(self):
        d = self.driver()
        d.camera_buttons['oak-d-pro-ff'].set_active(True)
        original_write = view.write_json

        def write(path, value):
            if path.name == 'camera-request.json':
                raise OSError('IPC directory is full')
            original_write(path, value)

        with patch.object(view, 'write_json', side_effect=write), patch.object(d.win, 'destroy') as close:
            d.start_camera_run.clicked()
            close.assert_called_once_with()
        self.assertTrue(d.failed)
        self.assertFalse((d.args.ipc/'camera-request.json').exists())
        self.assertEqual(json.loads((d.args.ipc/'command.json').read_text())['speed_m_per_s'], 0.)

    def next_session(self, d, name, model):
        session = d.args.control/name
        session.mkdir()
        ipc = session/'ipc'
        ipc.mkdir()
        view.write_json(d.args.control/'session.json', dict(ipc=str(ipc), run=str(session), camera_model=model))
        self.assertTrue(d.tick(), 'GTK should keep polling during a worker change')
        self.assertTrue((ipc/'view-ready').is_file(), 'new workers need a ready acknowledgement')
        return session, ipc

    def test_rebind_keeps_the_window_controls_and_only_accepts_new_policy(self):
        d = self.driver(course='random-512', cone_rows='right')
        window, canvas, controls = d.win.get_window(), d.image, d.camera_buttons
        d.buttons['external'].set_active(True)
        d.odometry_buttons['vo'].set_active(True)
        d.layers['path'].set_active(True)
        d.marker.set_active(True)
        pages = d.camera_settings.get_ancestor(Gtk.Notebook)
        settings = pages.get_ancestor(Gtk.Expander)
        settings.set_expanded(True)
        pages.set_current_page(1)
        d.set_fullscreen(True)
        d.chrome(True)
        d.pace_grid.get_child_at(2,0).set_active(False)
        d.pace_grid.get_child_at(2,1).set_active(False)
        d.pace_speed.set_value(.6)
        d.pace_corner.set_value(.35)
        d.pan.set_value(24.)
        d.observer['observer_pitch_deg'].set_value(36.)
        d.auto_button.set_active(True)
        d.camera_buttons['zed-2i'].set_active(True)
        old = d.args.ipc
        old_log = d.log
        d.reset_car_id = 7
        d.pickup_id = 9
        d.history.add_frame(dict(sequence=19, acquisition_ns=1), b'')
        d.snapshot = dict(status='ok')
        d.latest_policy = dict(sequence=19)
        d.start_camera_run.clicked()
        self.assertTrue(d.autonomous, 'stopping the old run must preserve the Autonomous selection')
        self.assertTrue(d.pace_enabled)
        with patch.object(d.win, 'is_active', return_value=True):
            run, ipc = self.next_session(d, 'second', 'zed-2i')
            command = lambda: json.loads((ipc/'command.json').read_text())
            first = command()
            self.assertEqual((d.args.ipc, d.args.run, Path(d.log.name)), (ipc, run, run/'display.jsonl'))
            self.assertTrue(old_log.closed)
            self.assertEqual((d.win.get_window(), d.image, d.camera_buttons), (window, canvas, controls))
            self.assertIn('ZED 2i', d.win.get_title())
            self.assertTrue(d.camera_buttons['zed-2i'].get_active())
            self.assertFalse(d.start_camera_run.is_sensitive())
            self.assertIsNone(d.snapshot)
            self.assertIsNone(d.latest_policy)
            self.assertFalse(d.history.frames or d.history.decisions)
            self.assertEqual((d.course, d.cone_rows, d.view), ('random-512', 'right', 'external'))
            self.assertTrue(d.marker.get_active() and d.layers['path'].get_active())
            self.assertEqual((settings.get_expanded(), pages.get_current_page(), d.immersive), (True, 1, True))
            self.assertTrue(d.auto_button.get_active() and d.win.get_child().get_sensitive())
            self.assertEqual((first['autonomous'], first['pace_enabled'], first['odometry_mode'],
                              first['speed_m_per_s'], first['throttle_pressed'], first['pickup_id'],
                              first['reset_car_id'], first['authority_epoch']), (True, True, 'vo', 0., False, 0, 0, 0))
            self.assertEqual((first['pace_speed_m_per_s'], first['observer_pitch_deg'], first['pan_command']),
                             (.6, 36., .4))
            self.assertAlmostEqual(first['pace_corner_accel_m_per_s2'], view.corner_accel_limit(.35))
            self.assertFalse(d.pace_grid.get_child_at(2,0).get_active() or d.pace_grid.get_child_at(2,1).get_active())
            self.assertFalse(json.loads((old/'command.json').read_text())['autonomous'])
            d.commands(time.monotonic_ns())
            self.assertEqual(command()['speed_m_per_s'], 0.)
            now = time.monotonic_ns()
            packet = dict(sequence=1, acquisition_ns=now, autonomous=True, authority_epoch=0,
                          manual_reset_epoch=0, odometry_mode='vo', max_age_ns=200_000_000,
                          policy=dict(fresh=True, motion_valid=True, command=dict(speed_m_per_s=.8, steering_rad=.1)))
            view.write_json(ipc/'filtered.json', packet)
            d.commands(now)
            self.assertEqual(command()['speed_m_per_s'], .8)
            d.camera_buttons['oak-d-pro-ff'].set_active(True)
            self.assertTrue(d.start_camera_run.is_sensitive())
            d.start_camera_run.clicked()
            self.assertEqual(json.loads((ipc/'camera-request.json').read_text())['camera_model'], 'oak-d-pro-ff')

    def test_startup_retry_rearms_input_and_requires_held_key_release(self):
        d = self.driver()
        key = SimpleNamespace(keyval=view.Gdk.KEY_w)
        pad = SimpleNamespace(armed=True, y_down=False, name='', cycle_pressed=False, sample=lambda focused: (0., 0., False))
        with patch.object(d.win, 'is_active', return_value=True), patch.object(d, 'pad', pad):
            d.on_key(d.win, key, True)
            d.commands(time.monotonic_ns())
            _, ipc = self.next_session(d, 'retry', 'd455')
            self.assertFalse(pad.armed)
            self.assertTrue(pad.y_down)
            d.on_key(d.win, key, True)  # auto-repeat while W is held from the previous run
            d.commands(time.monotonic_ns())
            self.assertEqual(json.loads((ipc/'command.json').read_text())['speed_m_per_s'], 0.)
            d.on_key(d.win, key, False)
            d.on_key(d.win, key, True)
            d.commands(time.monotonic_ns())
            self.assertEqual(json.loads((ipc/'command.json').read_text())['speed_m_per_s'], 4.)

    def test_held_keyboard_brake_survives_click_until_explicit_release(self):
        d = self.driver()
        key = SimpleNamespace(keyval=view.Gdk.KEY_space)
        throttle = SimpleNamespace(keyval=view.Gdk.KEY_w)
        with patch.object(d.win, 'is_active', return_value=True):
            d.auto_button.set_active(True)
            d.on_key(d.win, key, True)
            d.camera_buttons['zed-2i'].set_active(True)
            d.start_camera_run.clicked()
            _, ipc = self.next_session(d, 'held-brake', 'zed-2i')
            first = json.loads((ipc/'command.json').read_text())
            self.assertFalse(first['autonomous'])
            d.on_key(d.win, throttle, True)
            d.commands(time.monotonic_ns())
            self.assertEqual(json.loads((ipc/'command.json').read_text())['speed_m_per_s'], 0.)
            d.on_key(d.win, key, False)
            d.commands(time.monotonic_ns())
            self.assertEqual(json.loads((ipc/'command.json').read_text())['speed_m_per_s'], 4.)

    def test_keyboard_brake_tap_during_handoff_cancels_autonomous(self):
        for keyval in (view.Gdk.KEY_space, view.Gdk.KEY_s, view.Gdk.KEY_Down):
            with self.subTest(keyval=keyval):
                d = self.driver()
                d.auto_button.set_active(True)
                d.camera_buttons['zed-2i'].set_active(True)
                d.start_camera_run.clicked()
                old_stop = (d.args.ipc/'command.json').read_bytes()
                key = SimpleNamespace(keyval=keyval)
                d.on_key(d.win, key, True)
                d.on_key(d.win, key, False)
                self.assertFalse(d.auto_button.get_active())
                self.assertEqual((d.args.ipc/'command.json').read_bytes(), old_stop)
                _, ipc = self.next_session(d, 'tap', 'zed-2i')
                self.assertFalse(json.loads((ipc/'command.json').read_text())['autonomous'])

    def test_gamepad_brake_at_click_while_waiting_or_at_rebind_cancels_autonomous(self):
        for when in ('click', 'waiting', 'rebind'):
            with self.subTest(when=when):
                d = self.driver()
                # A disarmed controller still reports the brake. Ignore the other axes and buttons.
                pad = SimpleNamespace(armed=True, y_down=False, cycle_pressed=True, name='gamepad',
                                      brake=False, pan_axis=1., sample=lambda focused: (.8, .5, pad.brake))
                with patch.object(d, 'pad', pad), patch.object(d.win, 'is_active', return_value=True):
                    d.auto_button.set_active(True)
                    d.camera_buttons['zed-2i'].set_active(True)
                    pad.brake = when == 'click'
                    d.start_camera_run.clicked()
                    stop = (d.args.ipc/'command.json').read_bytes()
                    if when == 'waiting':
                        pad.brake = True
                        d.tick()
                    pad.brake = when == 'rebind'
                    if when != 'rebind':
                        d.tick()
                    self.assertEqual((d.args.ipc/'command.json').read_bytes(), stop)
                    _, ipc = self.next_session(d, 'gamepad-brake', 'zed-2i')
                    first = json.loads((ipc/'command.json').read_text())
                    self.assertEqual((first['autonomous'], first['speed_m_per_s'], first['throttle_pressed'],
                                      d.view, d.pan_target), (False, 0., False, 'camera', 0.))

    def test_one_view_process_acknowledges_two_supervisor_sessions(self):
        def wait_ready(process, ipc):
            deadline = time.monotonic() + 5
            while not (ipc/'view-ready').exists():
                self.assertIsNone(process.poll(), 'the original view process exited')
                self.assertLess(time.monotonic(), deadline, 'view-ready did not arrive')
                time.sleep(.01)

        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            first, second = root/'first', root/'second'
            first.mkdir()
            second.mkdir()
            process = subprocess.Popen([
                sys.executable, view.__file__, '--ipc', str(first), '--run', str(first), '--control', str(root),
                '--pipeline', 'camera', '--view', 'camera', '--camera-model', 'd455', '--no-pace-car',
            ])
            try:
                wait_ready(process, first)
                view.write_json(root/'session.json', dict(ipc=str(second), run=str(second), camera_model='zed-2i'))
                wait_ready(process, second)
                self.assertIsNone(process.poll())
                for folder in (first, second):
                    self.assertTrue((folder/'display.jsonl').is_file())
                    self.assertEqual(json.loads((folder/'command.json').read_text())['speed_m_per_s'], 0.)
            finally:
                process.terminate()
                process.wait(timeout=5)


if __name__ == '__main__':
    unittest.main()
