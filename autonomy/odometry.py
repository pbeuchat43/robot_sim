# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Isaac profile and compatibility imports for visual_odometry's desktop backend."""
from pathlib import Path
import sys

from policy_parameters import PARAMS

# Use the selected workspace component in the same way as the simulator's
# deployment and camera models. An installed package also supports standalone use.
_component = Path(__file__).resolve().parents[2] / "visual_odometry" / "python"
if _component.is_dir():
    sys.path.insert(0, str(_component))

from visual_odometry_backends.ros_motion import RosMotion
from visual_odometry_backends.desktop import (
    StereoVO as DesktopStereoVO, base_from_left_camera, imu_extrinsic_quaternion, pose_matrix,
)


class StereoVO(DesktopStereoVO):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, settings=PARAMS.odometry, **kwargs)
