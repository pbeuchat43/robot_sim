# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Steer and roll the two rendered front wheel assemblies on the campus Slash."""
import math
from pathlib import Path
import sys

sys.path.append(str(Path(__file__).resolve().parents[1] / "models"))
from campus_dimensions import WHEEL_RADIUS


class FrontWheels:
    def __init__(self, stage, robot_path):
        from pxr import UsdGeom

        self.rotations = []
        for name in ("FrontLeft", "FrontRight"):
            wheel = UsdGeom.Xform.Get(stage, f"{robot_path}/Wheels/{name}")
            hub, facing = wheel.GetOrderedXformOps()
            motion = wheel.AddRotateXYZOp(opSuffix="wheelMotion")
            motion.Set((0., 0., 0.))
            # Keep the stock right-wheel flip innermost. Both wheels then roll
            # about chassis +Y, steer about +Z, and remain centred on their hubs.
            wheel.SetXformOpOrder([hub, motion, facing])
            self.rotations.append(motion)

    def update(self, steering_rad, left_travel_m, right_travel_m):
        """Apply the current steering and signed distance travelled by each front wheel."""
        steer_deg = math.degrees(steering_rad)
        for rotation, travel in zip(self.rotations, (left_travel_m, right_travel_m)):
            roll_deg = math.degrees(math.remainder(travel / WHEEL_RADIUS, math.tau))
            rotation.Set((0., roll_deg, steer_deg))
