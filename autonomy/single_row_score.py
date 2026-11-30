# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Offline clearance of the whole vehicle to the single measured row, including its open ends."""
import math

import numpy as np

from evaluate import replay_steps
from variable_s import DESIGNS  # Registers the shared numeric course-scoring modules.
from closed_loop import BODY_RADIUS, cone_gaps, swept_minimum, unit_vector, wall_gaps


def score_sweep(course, projection, rows, fps, mode):
    """Certify between-capture clearance up to and including the first finish capture."""
    row = np.asarray([(c.x, c.y) for c in course.cones])
    side = course.cones[0].side
    sign = 1 if side == "left" else -1
    poses = [rows[0]["truth_xy_yaw"]]
    captures = [rows[0]["sequence"]]
    times = [rows[0]["simulation_time_s"]]
    half_travel = []
    for first, second in zip(rows, rows[1:]):
        for elapsed, pose, _, _, travel, curvature in replay_steps(first, fps, mode):
            poses.append(second["truth_xy_yaw"] if math.isclose(elapsed, 1/fps) else pose)
            captures.append(second["sequence"])
            times.append(first["simulation_time_s"]+elapsed)
            half_travel.append(.5*abs(travel)*(1+BODY_RADIUS*abs(curvature)))
    poses = np.asarray(poses)
    row_gaps, flanges = [], []
    for batch in range(0, len(poses), 128):
        block = poses[batch:batch+128]
        directions = unit_vector(block[:,2])
        _, margins = wall_gaps(block[:,:2], directions, row, sign)
        row_gaps.extend(margins)
        flanges.extend(cone_gaps(block[:,:2], directions, row))
    first_departure = None
    for i, (boundary, flange) in enumerate(zip(row_gaps, flanges)):
        if boundary <= 0 or flange <= 0:
            kind = "both" if max(boundary, flange) <= 0 else "footprint_boundary" if boundary <= 0 else "cone_flange"
            x, y, yaw = map(float, poses[i])
            first_departure = dict(kind=kind, sequence=captures[i], simulation_time_s=times[i],
                                   x_m=x, y_m=y, yaw_rad=yaw, station_m=projection.project(x,y)[0],
                                   lane_margin_m=float(boundary), cone_clearance_m=float(flange))
            break
    return dict(physical_row=side, cone_count=len(row), first_departure=first_departure,
                replayed_substeps=len(half_travel),
                minimum_sampled_row_margin_m=float(min(row_gaps)),
                minimum_sampled_cone_clearance_m=float(min(flanges)),
                minimum_swept_row_margin_m=swept_minimum(row_gaps, np.asarray(half_travel)),
                minimum_swept_body_to_cone_flange_m=swept_minimum(flanges, np.asarray(half_travel)))
