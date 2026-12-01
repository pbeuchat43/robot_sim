# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Single-writer, latest-value snapshots shared by the local driving processes.

The launcher creates a fresh private directory on tmpfs for each session.
Readers opening a path see either the previous snapshot or the complete new one.
"""
import json
import os
import struct


CAMERA_HEADER = struct.Struct("!QQ")
MAX_SPEED_M_PER_S = 5.0
MAX_STEERING_RAD = 0.45
DEFAULT_GRIP = 0.8


def write_json(path, value):
    temp = path.with_suffix(".tmp")
    temp.write_text(json.dumps(value, separators=(",", ":"), allow_nan=False))
    os.replace(temp, path)


def write_camera(ipc_dir, sequence, acquisition_ns, rgb):
    target = ipc_dir / "camera.rgb"
    temp = target.with_suffix(".tmp")
    with temp.open("wb") as stream:
        stream.write(CAMERA_HEADER.pack(sequence, acquisition_ns))
        stream.write(memoryview(rgb).cast("B"))
    os.replace(temp, target)
