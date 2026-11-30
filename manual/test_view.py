# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Exercise the workstation gamepad mapping using SDL's virtual GameController device."""
import ctypes as C
from pathlib import Path
import tempfile
import unittest

from gamepad import Gamepad
from manual_ipc import write_camera
from view import keyboard_command, read_snapshot


class LocalInputs(unittest.TestCase):
    def test_keyboard_steers_and_brakes(self):
        self.assertEqual(keyboard_command({'Up','a'},0,0,False), (1,1))
        self.assertEqual(keyboard_command({'Right'},.45,0,False), (.45,-1))
        self.assertEqual(keyboard_command({'d','a'},.6,.4,False), (.6,0))
        for brake in ('s','Down','space'):
            self.assertEqual(keyboard_command({'w',brake},1,1,False), (0,0))
        self.assertEqual(keyboard_command({'w'},1,1,True), (0,0))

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
        self.assertEqual(pad.sample(True), (0.,0.,False))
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
