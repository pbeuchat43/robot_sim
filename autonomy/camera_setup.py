# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Camera calibration shared by the autonomous renderer, controller and evaluator."""
from pathlib import Path
import sys

MODELS = Path(__file__).resolve().parents[1] / "models"
sys.path.insert(0, str(MODELS))
from camera_profiles import CAMERA_MODELS, load_profile

GRID = ("width", "height", "fx", "fy", "cx", "cy")
FRAMES = dict(rgb="front_camera_optical", left="front_camera_left_optical",
              right="front_camera_right_optical", imu="front_camera_imu")


def base_from_mount(mount):
    import numpy as np
    from imu import rot_rpy

    result = np.eye(4)
    result[:3, :3] = rot_rpy(*mount["rotation_rpy_rad"])
    result[:3, 3] = mount["translation_m"]
    return result


def grid(camera):
    return {field: getattr(camera, field) for field in GRID}


def check_grids(meta, profile):
    """Check the actual USD grids against independent per-unit calibration before consuming pixels."""
    import math

    if (meta["camera_model"] != profile.name or meta["optical_frame"] != FRAMES["rgb"]
            or not math.isclose(meta["stereo_baseline_m"], profile.baseline_m, abs_tol=1e-8)):
        raise ValueError("Wrong camera model, optical frame or baseline")
    for camera, actual in ((profile.rgb, meta), (profile.left, meta["stereo_left"]),
                           (profile.right, meta["stereo_right"])):
        expected = grid(camera)
        for key in GRID:
            if key in ("height", "width"):
                valid = type(actual[key]) is int and actual[key] == expected[key]
            else:
                valid = math.isclose(actual[key], expected[key], abs_tol=.001, rel_tol=0.)
            if not valid:
                raise ValueError(f"{profile.name}: rendered {key} {actual[key]} differs from calibrated {expected[key]}")


def stereo_pair(stream, capture, read_exact):
    """Decode mono eyes at their own size. Generic runs share the left RGB render."""
    import cv2
    import numpy as np

    def eye(meta):
        h, w = meta["height"], meta["width"]
        return np.frombuffer(read_exact(stream, h*w), np.uint8).reshape(h, w)

    meta = capture.meta
    if meta.get("camera_model", "generic") == "generic":
        return cv2.cvtColor(capture.bgr, cv2.COLOR_BGR2GRAY), eye(meta)
    return eye(meta["stereo_left"]), eye(meta["stereo_right"])


def mount_from_imu(profile, config):
    """Apply user-specified housing-axis translation and rotation corrections to the factory transform."""
    from imu import compose, rot_rpy
    from math import radians

    factory = profile.mount_from_imu
    correction = rot_rpy(*map(radians, config["mount_rpy_deg"]))
    rotation = compose(correction,[row[:3] for row in factory[:3]])
    return [[*row, factory[i][3] + config["mount_offset_m"][i]] for i,row in enumerate(rotation)] + [[0,0,0,1]]


def from_left(left_in_mount, sensor_in_mount):
    """Rigid transform from a sensor frame into the left eye, using row-major column-vector convention."""
    from imu import dot

    axes = list(zip(*(row[:3] for row in left_in_mount[:3])))
    delta = [b[3]-a[3] for a,b in zip(left_in_mount[:3],sensor_in_mount[:3])]
    sensor_axes = list(zip(*(row[:3] for row in sensor_in_mount[:3])))
    return [[*(dot(axis,other) for other in sensor_axes), dot(axis,delta)] for axis in axes]+[[0,0,0,1]]


STEREO_BODY = "front_camera_stereo_body"
# Optical (right, down, forward) from camera body (forward, left, up), same origin.
OPTICAL_FROM_BODY = [[0.,-1.,0.,0.],[0.,0.,-1.,0.],[1.,0.,0.,0.],[0.,0.,0.,1.]]
