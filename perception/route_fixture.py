# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Surveyed red-face center and dimensions for the two stop-sign fixtures, in metres."""
from dataclasses import dataclass
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "models"))
from camera_profiles import CAMERA_MODELS, load_profile


@dataclass(frozen=True)
class RouteFixture:
    center: tuple[float, float, float]
    plate_half_width: float

    @property
    def face_half_width(self):
        return .369 * (self.plate_half_width / .39)


def get_fixture(scenario):
    fixtures = {
        "route": RouteFixture((3.2, 0., .58), .39),
        "campus": RouteFixture((3.2, 0., .20), .15),
    }
    return fixtures[scenario]
