# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Exercise the workstation gamepad mapping using SDL's virtual GameController device."""
import ctypes as C
import contextlib
import io
import json
import math
from pathlib import Path
from runpy import run_path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from gamepad import Gamepad
from manual_ipc import MAX_STEERING_RAD, write_camera
from view import Driver, Gtk, keyboard_command, read_snapshot


class LocalInputs(unittest.TestCase):
    def test_launcher_speed_and_grip(self):
        # The manual and autonomy launchers are both named run.py.
        parse_args = run_path(str(Path(__file__).with_name("run.py")))["parse_args"]
        settings = parse_args([])
        self.assertEqual((settings.max_speed, settings.grip), (5., .8))
        for speed,grip in ((1.,0.), (5.,1.), (2.5,.3)):
            settings = parse_args(['--max-speed',str(speed),'--grip',str(grip)])
            self.assertEqual((settings.max_speed, settings.grip), (speed,grip))
        for option,value in (('--max-speed','0'),('--max-speed','5.01'),('--max-speed','nan'),
                             ('--grip','-.001'),('--grip','1.01'),('--grip','nan')):
            with self.subTest(option=option,value=value), contextlib.redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit):
                    parse_args([option,value])

    def test_full_throttle_grip_changes_and_focus_release_share_command_snapshot(self):
        with tempfile.TemporaryDirectory() as tmp:
            ipc = Path(tmp)
            driver = Driver.__new__(Driver)
            driver.args = SimpleNamespace(ipc=ipc, demo=False, max_speed=5.)
            driver.pickup_id, driver.pickup_phase = 0, None
            driver.odometry_mode, driver.odometry_epoch, driver.switching_course = 'vio', 0, None
            driver.pad = None
            driver.pace_enabled = False
            driver.reset_car_id = driver.reset_pace_id = 0
            driver.win = SimpleNamespace(is_active=lambda:True)
            driver.view = 'camera'
            driver.autonomous = False
            driver.authority_epoch = driver.policy_reset_id = driver.last_command_ns = 0
            driver.observer = {}
            driver.pan = Gtk.Adjustment(value=0.,lower=-60.,upper=60.)
            driver.pan_target = 0.
            driver.keys = {'w','d'}
            driver.grip = Gtk.Adjustment(value=.5,lower=0,upper=1,step_increment=.01)
            driver.max_speed = Gtk.Adjustment(value=5.,lower=0,upper=5,step_increment=.1)
            driver.pace_speed, driver.pace_corner = driver.max_speed, driver.grip
            for i,(grip,limit) in enumerate(((0.,5.),(.68,1.5),(.8,0.),(1.,3.5)),start=1):
                driver.grip.set_value(grip)
                driver.max_speed.set_value(limit)
                driver.commands(i)
                command = json.loads((ipc/'command.json').read_text())
                self.assertEqual((command['speed_m_per_s'],command['steering_rad'],command['grip']), (limit,-.45,grip))
                self.assertTrue(command['throttle_pressed'])
            driver.keys.add('space')
            driver.commands(i+1)
            command = json.loads((ipc/'command.json').read_text())
            self.assertEqual((command['speed_m_per_s'],command['throttle_pressed']), (0.,True))
            driver.on_blur()
            command = json.loads((ipc/'command.json').read_text())
            self.assertEqual((command['speed_m_per_s'],command['steering_rad'],command['grip']), (0.,0.,1.))
            self.assertFalse(driver.keys)
            self.assertFalse(command['throttle_pressed'])

    def test_trigger_stays_proportional_as_limit_changes(self):
        with tempfile.TemporaryDirectory() as tmp:
            ipc = Path(tmp)
            driver = Driver.__new__(Driver)
            driver.args = SimpleNamespace(ipc=ipc, demo=False, max_speed=2.)
            driver.pickup_id, driver.pickup_phase = 0, None
            driver.odometry_mode, driver.odometry_epoch, driver.switching_course = 'vio', 0, None
            driver.pad = SimpleNamespace(sample=lambda active:(.4,0.,False), cycle_pressed=False)
            driver.pace_enabled = False
            driver.reset_car_id = driver.reset_pace_id = 0
            driver.win = SimpleNamespace(is_active=lambda:True)
            driver.view = 'camera'
            driver.autonomous = False
            driver.authority_epoch = driver.policy_reset_id = driver.last_command_ns = 0
            driver.observer = {}
            driver.pan = Gtk.Adjustment(value=0.,lower=-60.,upper=60.)
            driver.pan_target = 0.
            driver.keys = set()
            driver.grip = Gtk.Adjustment(value=.8, lower=0., upper=1.)
            driver.max_speed = Gtk.Adjustment(value=2., lower=0., upper=5., step_increment=.1)
            driver.pace_speed, driver.pace_corner = driver.max_speed, driver.grip
            for stamp,(limit,target) in enumerate(((2.,.8),(1.,.4),(3.5,1.4)),start=1):
                driver.max_speed.set_value(limit)
                driver.commands(stamp)
                command = json.loads((ipc/'command.json').read_text())
                self.assertAlmostEqual(command['speed_m_per_s'],target)

    def test_keyboard_steers_and_brakes(self):
        self.assertEqual(keyboard_command({'Up','a'},0,0,False), (1,1))
        self.assertEqual(keyboard_command({'Right'},.45,0,False), (.45,-1))
        self.assertEqual(keyboard_command({'d','a'},.6,.4,False), (.6,0))
        self.assertEqual(keyboard_command({'r','a'},0,0,False), (-1,1))
        self.assertEqual(keyboard_command({'r','space'},0,0,False), (0,0))
        for brake in ('s','Down','space'):
            self.assertEqual(keyboard_command({'w',brake},1,1,False), (0,0))
        self.assertEqual(keyboard_command({'w'},1,1,True), (0,0))

    def test_focused_brake_takes_over_while_throttle_and_buttons_are_disarmed(self):
        sdl = Mock()
        sdl.SDL_InitSubSystem.return_value = 0
        sdl.SDL_NumJoysticks.return_value = 1
        sdl.SDL_IsGameController.return_value = sdl.SDL_GameControllerGetAttached.return_value = 1
        sdl.SDL_GameControllerOpen.return_value = 1
        sdl.SDL_GameControllerName.return_value = b'Test controller'
        axes = {0: -32767, 2: -32767, 4: 32767, 5: 32767}
        buttons = {1, 3}
        sdl.SDL_GameControllerGetAxis.side_effect = lambda handle, axis: axes[axis]
        sdl.SDL_GameControllerGetButton.side_effect = lambda handle, button: button in buttons
        with patch('gamepad.C.CDLL', return_value=sdl):
            pad = Gamepad()
        self.addCleanup(pad.close)
        self.assertEqual(pad.sample(False), (0., 0., False))
        self.assertEqual(pad.sample(True), (0., 0., True))
        self.assertEqual((pad.armed, pad.cycle_pressed, pad.pan_axis, pad.reverse_held), (False, False, 0., False))
        axes[4] = 0
        self.assertEqual(pad.sample(True), (0., 0., False))
        self.assertFalse(pad.armed)
        axes[5] = 0
        buttons.clear()
        self.assertEqual(pad.sample(True), (0., 1., False))
        axes[5] = 32767
        self.assertEqual(pad.sample(True), (1., 1., False))

    def test_virtual_gamepad_hotplug_brake_and_focus(self):
        pad = Gamepad()
        self.addCleanup(pad.close)
        sdl = pad.lib
        if sdl.SDL_NumJoysticks():
            self.skipTest('virtual-input test needs no physical gamepad attached')
        sdl.SDL_JoystickOpen.restype = C.c_void_p
        sdl.SDL_JoystickSetVirtualAxis.argtypes = [C.c_void_p,C.c_int,C.c_int16]
        sdl.SDL_JoystickSetVirtualButton.argtypes = [C.c_void_p,C.c_int,C.c_uint8]
        sdl.SDL_JoystickClose.argtypes = [C.c_void_p]
        idx = sdl.SDL_JoystickAttachVirtual(1, 6, 16, 0)
        self.assertGreaterEqual(idx, 0, sdl.SDL_GetError())
        joy = sdl.SDL_JoystickOpen(idx)
        self.assertTrue(joy)
        self.addCleanup(sdl.SDL_JoystickClose, joy)
        set_axis = lambda axis, value: sdl.SDL_JoystickSetVirtualAxis(joy, axis, value)
        for i in (4,5):  # SDL's virtual triggers use the full raw signed axis range.
            set_axis(i, -32768)
        self.assertEqual(pad.sample(True), (0.,0.,False))
        set_axis(0, -32768)
        set_axis(5, 32767)
        self.assertEqual(pad.sample(True), (1.,1.,False))
        set_axis(2, -32768)
        sdl.SDL_JoystickSetVirtualButton(joy,1,1)
        self.assertEqual(pad.sample(True), (1.,1.,False))
        self.assertTrue(pad.reverse_held)
        self.assertEqual(pad.pan_axis, 1.)
        sdl.SDL_JoystickSetVirtualButton(joy,1,0)
        set_axis(2, 0)
        pad.sample(True)
        self.assertFalse(pad.reverse_held)
        self.assertEqual(pad.pan_axis, 0.)
        # Small deflections must give a measurable, sub-degree wheel adjustment in either direction.
        for direction in (-1, 1):
            previous = 0.
            for stick, low_deg, high_deg in ((.01, 0., 0.), (.021, 0., .02),
                                             (.05, .10, .35), (.10, .35, .8),
                                             (.25, 1., 2.2), (.50, 4., 7.), (1., 25.7, 25.8)):
                set_axis(0, round(-32767*direction*stick))
                angle = math.degrees(MAX_STEERING_RAD * pad.sample(True)[1]) * direction
                with self.subTest(direction=direction, stick=stick):
                    self.assertLessEqual(low_deg, angle)
                    self.assertLessEqual(angle, high_deg)
                    if stick > .01:
                        self.assertGreater(angle, previous)
                previous = angle
        set_axis(0, -32768)
        sdl.SDL_JoystickSetVirtualButton(joy,3,1)
        self.assertEqual(pad.sample(True), (1.,1.,False))
        self.assertTrue(pad.cycle_pressed)
        pad.sample(True)
        self.assertFalse(pad.cycle_pressed)
        sdl.SDL_JoystickSetVirtualButton(joy,3,0)
        pad.sample(True)
        self.assertFalse(pad.cycle_pressed)
        sdl.SDL_JoystickSetVirtualButton(joy,3,1)
        pad.sample(True)
        self.assertTrue(pad.cycle_pressed)
        sdl.SDL_JoystickSetVirtualButton(joy,3,0)
        set_axis(4, 32767)
        self.assertTrue(pad.sample(True)[2])
        self.assertEqual(pad.sample(False), (0.,0.,False))
        self.assertEqual(pad.sample(True), (0.,0.,True))
        for i in (4,5):
            set_axis(i, -32768)
        self.assertEqual(pad.sample(True), (0.,1.,False))
        set_axis(5, 32767)
        self.assertEqual(pad.sample(True), (1.,1.,False))
        self.assertEqual(sdl.SDL_JoystickDetachVirtual(idx), 0)
        self.assertEqual(pad.sample(True), (0.,0.,False))
        self.assertEqual(pad.name, '')

    def test_rgbsnapshot_uses_renderer_layout(self):
        with tempfile.TemporaryDirectory() as folder:
            rgb = bytes([32, 64, 128]) * (640*480)
            write_camera(Path(folder), 14, 53, rgb)
            sample, pixels = read_snapshot(Path(folder)/'camera.rgb', 'camera')
            self.assertEqual(sample['sequence'], 14)
            self.assertEqual(sample['acquisition_ns'], 53)
            self.assertEqual(pixels, rgb)


if __name__ == '__main__':
    unittest.main()
