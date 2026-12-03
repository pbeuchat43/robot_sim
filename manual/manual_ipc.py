# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Single-writer, latest-value snapshots shared by the local driving processes.

The launcher creates a fresh private directory on tmpfs for each session.
Readers opening a path see either the previous snapshot or the complete new one.
"""
import json
import os
import struct


CAMERA_HEADER = struct.Struct("!QQII")  # sequence, monotonic capture ns, width, height
MAX_SPEED_M_PER_S = 5.0
MAX_STEERING_RAD = 0.45
DEFAULT_GRIP = 0.8
ODOMETRY_MODES = ("vio", "vo", "off")


def write_json(path, value):
    temp = path.with_suffix(".tmp")
    temp.write_text(json.dumps(value, separators=(",", ":"), allow_nan=False))
    os.replace(temp, path)


def write_camera(ipc_dir, sequence, acquisition_ns, rgb, *, name="camera.rgb"):
    pixels = memoryview(rgb)
    if pixels.ndim == 1 and pixels.nbytes == 640*480*3:
        # Legacy callers supply the generic camera as one packed byte buffer.
        pixels = pixels.cast("B", shape=(480,640,3))
    if pixels.ndim != 3 or pixels.shape[2] != 3 or pixels.format != "B" or not pixels.c_contiguous:
        raise ValueError("Camera snapshots require tightly packed RGB8 pixels")
    height, width, _ = pixels.shape
    target = ipc_dir / name
    temp = target.with_suffix(".tmp")
    with temp.open("wb") as stream:
        stream.write(CAMERA_HEADER.pack(sequence, acquisition_ns, width, height))
        stream.write(pixels.cast("B"))
    os.replace(temp, target)
