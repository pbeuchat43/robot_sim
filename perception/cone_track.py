# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Survey and vehicle trajectory for the 1.2-m-wide blue-cone course. Metres, ROS FLU."""
from dataclasses import dataclass
import math


HEIGHT_M = .080
BODY_RADIUS_M = .035
TIP_RADIUS_M = .006
FLANGE_RADIUS_M = .0425
FLANGE_HEIGHT_M = .0013
WIDTH_M = 1.20
RADIUS_M = 7.0
DURATION_S = 8
SPEED_M_PER_S = .55


@dataclass(frozen=True)
class Cone:
    id: str
    side: str
    x: float
    y: float


def arc_point(angle, left_offset=0.0):
    radius = RADIUS_M - left_offset
    return radius * math.sin(angle), RADIUS_M - radius * math.cos(angle)


def boundary(side, offset, start, gaps):
    # Each side advances along its OWN arc length. Staggered starts and different
    # repeatable gaps give independent boundaries without paired gates.
    cones = []
    distance = start
    while distance < 8.3:
        angle = distance / (RADIUS_M - offset)
        x, y = arc_point(angle, offset)
        cones.append(Cone(f"{side[0].upper()}{len(cones) + 1:02}", side, x, y))
        distance += gaps[(len(cones) - 1) % len(gaps)]
    return tuple(cones)


CONES = (boundary("left", WIDTH_M / 2, -.22, (.49, .53, .47, .52, .49))
         + boundary("right", -WIDTH_M / 2, .06, (.52, .47, .51, .48, .53)))


def route_pose(sequence, fps=30):
    """Return ((base_x, base_y, 0), tangent_yaw) for a 1-based capture."""
    if not isinstance(fps, int) or fps < 1 or not 1 <= sequence <= DURATION_S * fps:
        raise ValueError("capture or fps outside the cone route")
    angle = ((sequence - 1) / fps) * SPEED_M_PER_S / RADIUS_M
    return (*arc_point(angle), 0.0), angle
