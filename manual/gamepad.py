# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Local SDL2 GameController input, using the workstation's existing SDL mapping database."""
import ctypes as C
from ctypes.util import find_library
import math
from pathlib import Path


def steering_from_axis(raw):
    """Return signed steering, with fine control near center and full lock at the endpoints."""
    center_trim = .02
    travel = min(1., abs(raw) / 32767.)
    if travel <= center_trim:
        return 0.
    # Rescale the active range so crossing the center trim never steps the wheel angle.
    active = (travel - center_trim) / (1. - center_trim)
    return math.copysign(.25 * active + .75 * active**3, -raw)


class Gamepad:
    def __init__(self):
        local = Path(__file__).resolve().parents[1] / '.local/detector/.pixi/envs/default/lib/libSDL2-2.0.so.0'
        self.lib = C.CDLL(str(local) if local.exists() else (find_library('SDL2-2.0') or 'libSDL2-2.0.so.0'))
        self.handle = None
        self.name = ''
        self.armed = False
        self.y_down = True
        self.cycle_pressed = False
        self.pan_axis = 0.
        self.reverse_held = False
        # Use joystick events without allocating a second display window. GTK owns focus.
        functions = {
            'SDL_SetHint': (C.c_int, C.c_char_p, C.c_char_p),
            'SDL_InitSubSystem': (C.c_int, C.c_uint), 'SDL_QuitSubSystem': (None, C.c_uint),
            'SDL_PumpEvents': (None,), 'SDL_FlushEvents': (None, C.c_uint, C.c_uint),
            'SDL_NumJoysticks': (C.c_int,), 'SDL_IsGameController': (C.c_int, C.c_int),
            'SDL_GameControllerOpen': (C.c_void_p, C.c_int), 'SDL_GameControllerClose': (None, C.c_void_p),
            'SDL_GameControllerGetAttached': (C.c_int, C.c_void_p), 'SDL_GameControllerUpdate': (None,),
            'SDL_GameControllerName': (C.c_char_p, C.c_void_p),
            'SDL_GameControllerGetButton': (C.c_uint8, C.c_void_p, C.c_int),
            'SDL_GameControllerGetAxis': (C.c_int16, C.c_void_p, C.c_int), 'SDL_GetError': (C.c_char_p,),
        }
        for name, (result, *args) in functions.items():
            fn = getattr(self.lib, name)
            fn.restype, fn.argtypes = result, args
        self.lib.SDL_SetHint(b'SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS', b'1')
        if self.lib.SDL_InitSubSystem(0x2000) != 0:  # SDL_INIT_GAMECONTROLLER
            raise OSError(self.lib.SDL_GetError().decode(errors='replace'))

    def close(self):
        if self.handle:
            self.lib.SDL_GameControllerClose(self.handle)
            self.handle = None
        self.lib.SDL_QuitSubSystem(0x2000)

    def sample(self, focused):
        """Normalized throttle, steering (left positive), and brake. Re-arm on released triggers."""
        sdl = self.lib
        self.cycle_pressed = False
        self.pan_axis = 0.
        self.reverse_held = False
        sdl.SDL_PumpEvents()
        sdl.SDL_FlushEvents(0x600, 0x6ff)  # We read the current state, including hotplug, each poll.
        if self.handle and not sdl.SDL_GameControllerGetAttached(self.handle):
            sdl.SDL_GameControllerClose(self.handle)
            self.handle, self.name, self.armed, self.y_down = None, '', False, True
        if not self.handle:
            for idx in range(sdl.SDL_NumJoysticks()):
                if sdl.SDL_IsGameController(idx):
                    self.handle = sdl.SDL_GameControllerOpen(idx)
                    if self.handle:
                        self.name = (sdl.SDL_GameControllerName(self.handle) or b'Gamepad').decode(errors='replace')
                        break
        if not self.handle:
            return 0., 0., False
        sdl.SDL_GameControllerUpdate()
        stick, lt, rt = (sdl.SDL_GameControllerGetAxis(self.handle, axis) for axis in (0, 4, 5))
        y_down = bool(sdl.SDL_GameControllerGetButton(self.handle, 3))  # SDL_CONTROLLER_BUTTON_Y
        if not focused:
            self.armed = False
        elif lt < 1600 and rt < 1600 and not y_down:
            self.armed = True
        self.cycle_pressed = self.armed and y_down and not self.y_down
        self.y_down = y_down
        brake = focused and lt > 1600
        if not self.armed:
            return 0., 0., brake
        right = sdl.SDL_GameControllerGetAxis(self.handle, 2)/32767.
        if abs(right) > .10:
            self.pan_axis = max(-1., min(1., -math.copysign((abs(right)-.10)/.90, right)))
        self.reverse_held = bool(sdl.SDL_GameControllerGetButton(self.handle, 1))  # B
        return max(0., (rt/32767. - .045)/.955), steering_from_axis(stick), brake
