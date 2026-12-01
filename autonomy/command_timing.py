# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Schedule a fixed capture-to-command delay on the autonomous plant's simulation clock."""
from collections import deque
import math

from plant import step

NS = 1_000_000_000


class CommandSchedule:
    """One ordered request per capture. Each advance integrates [capture, next capture)."""

    def __init__(self, fps, delay_ms):
        if type(fps) is not int or not 1 <= fps <= 120:
            raise ValueError("Camera rate must be an integer in 1..120 Hz")
        if not math.isfinite(delay_ms * 1e6) or delay_ms < 0:
            raise ValueError("Command delay must be finite and nonnegative")
        self.fps = fps
        self.delay_ns = round(delay_ms * 1e6)
        # Work in exact fractions of a camera period until the plant needs seconds.
        # This keeps 100 ms at 30 Hz on the third boundary, with no clock drift.
        self._whole_frames, phase = divmod(self.delay_ns * fps, NS)
        self._offset_s = phase / (fps * NS)
        self._sequence = 0
        self._submitted = False
        self._pending = deque()
        self._speed = self._steering = 0.
        self.active_sequence = 0  # neutral target before the first command

    def times(self, sequence):
        capture = round((sequence - 1) * NS / self.fps)
        return capture, capture + self.delay_ns

    @property
    def pending_count(self):
        return len(self._pending)

    def submit(self, sequence, speed, steering):
        if self._submitted or sequence != self._sequence + 1:
            raise ValueError("Submit one consecutive command per capture interval")
        capture, apply = self.times(sequence)
        command = dict(source_sequence=sequence, capture_sim_ns=capture, apply_sim_ns=apply,
                       speed_m_per_s=speed, steering_rad=steering)
        self._pending.append(command)
        self._sequence = sequence
        self._submitted = True
        return command

    def advance(self, base, actuators, mode, trace=None):
        if not self._submitted:
            raise ValueError("Advance requires the current capture's command")
        speed, steering = self._speed, self._steering
        applied = []
        change = None
        if len(self._pending) > self._whole_frames:
            command = self._pending.popleft()
            self.active_sequence = command["source_sequence"]
            self._speed, self._steering = command["speed_m_per_s"], command["steering_rad"]
            if self._offset_s:
                change = (self._offset_s, self._speed, self._steering)
            else:
                speed, steering = self._speed, self._steering
            applied.append(command)
        base, actuators = step(base, actuators, speed, steering, 1/self.fps, mode, trace, change=change)
        self._submitted = False
        return base, actuators, applied
