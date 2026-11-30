# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Lossless, sequence-indexed copies of the actual rectified images supplied to cuVSLAM."""
import os
from pathlib import Path
import numpy as np


def save_pair(folder, sequence, left, right):
    if left.shape != right.shape or left.ndim != 2 or left.dtype != np.uint8 or right.dtype != np.uint8:
        raise ValueError("expected equally sized left and right mono8 images")
    path = Path(folder) / f"{sequence:06d}.npy"
    temporary = path.with_suffix(".part")
    with temporary.open("wb") as stream:
        np.save(stream, np.stack((left, right)), allow_pickle=False)
    os.replace(temporary, path)


def read_pair(folder, sequence, *, width, height):
    pair = np.load(Path(folder) / f"{sequence:06d}.npy", allow_pickle=False)
    if pair.dtype != np.uint8 or pair.shape != (2, height, width):
        raise ValueError(f"stereo pair {sequence} differs from recorded calibration")
    return pair[0], pair[1]
