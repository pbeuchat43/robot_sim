# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Read calibrated sensor geometry without importing USD or imaging libraries.

Transforms use column vectors: X_mount = R @ X_sensor + t. Translation is in
metres. Mount axes are forward/left/up, optical axes are right/down/forward.
"""
from dataclasses import dataclass
from functools import lru_cache
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parent / "cameras"
CAMERA_MODELS = ("generic", "d455", "oak-d-pro-ff", "oak-d-pro-ff-97", "zed-2i")


@dataclass(frozen=True)
class Eye:
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float
    mount_from_optical: list


@dataclass(frozen=True)
class CameraProfile:
    name: str
    rgb: Eye
    left: Eye
    right: Eye
    baseline_m: float
    mount_from_imu: list
    imu: dict
    metadata: dict


@lru_cache(maxsize=len(CAMERA_MODELS))
def load_profile(name):
    if name not in CAMERA_MODELS:
        raise ValueError(f"Unknown camera model {name!r}; choose from {', '.join(CAMERA_MODELS)}")
    record = json.loads((ROOT / "rigs.json").read_text())[name]
    for key in ("rgb", "left", "right"):
        record[key] = Eye(**record[key])
    return CameraProfile(name=name, **record)
