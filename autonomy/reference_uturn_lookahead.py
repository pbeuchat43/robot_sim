#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Measure wheel lookahead with a known shuttle path and the limited bicycle plant."""
import argparse
import json
import math
from pathlib import Path

import numpy as np

from analyze_hairpin_apex import rear, survey_drive
from policy import pursuit
from policy_parameters import PARAMS
from variable_s import course_archive, fixtures, start_pose
from stress_series.shuttle import ShuttleClearance


COURSE = "double-turnaround-j08"
START_STATIONS = {"east": 18.0, "west": 78.568890064}
LOOKAHEADS = (0.5, 0.6, 0.7, 0.8, 0.9, 1.0)


class SurveyedPassage:
    """Track progress on one continuous passage, even where outgoing and return straights coincide."""

    def __init__(self, points, walls, pose, cruise_m_per_s, fps):
        self.route = points
        self.walls = walls
        self.links = np.diff(points, axis=0)
        self.lengths = np.linalg.norm(self.links, axis=1)
        self.station = np.r_[0., np.cumsum(self.lengths)]
        heading = np.array([math.cos(pose[2]), math.sin(pose[2])])
        aligned = np.flatnonzero(self.links @ heading > 0)
        self.last = self.station[aligned[np.argmin(np.linalg.norm(points[aligned] - rear(pose), axis=1))]]
        self.window = 2 * cruise_m_per_s / fps + np.max(self.lengths)

    def project(self, point):
        active = np.flatnonzero(np.abs(self.station[:-1] - self.last) <= self.window)
        delta = point - self.route[active]
        fraction = np.clip(np.sum(delta * self.links[active], axis=1) / self.lengths[active]**2, 0., 1.)
        best = np.argmin(np.linalg.norm(delta - fraction[:, None] * self.links[active], axis=1))
        i = active[best]
        self.last = self.station[i] + fraction[best] * self.lengths[i]
        return self.last, math.atan2(*self.links[i, ::-1])

    def circle_pursuit(self, pose, station, radius):
        co, si = math.cos(pose[2]), math.sin(pose[2])
        chassis = (self.route[self.station >= station] - pose[:2]) @ np.array([[co, -si], [si, co]])
        return pursuit(np.vstack(([-PARAMS.vehicle.wheelbase_m / 2, 0.], chassis)), radius)


def run():
    trials = []
    points, stations = map(np.asarray, fixtures.shuttle_stations())
    fps, speed = 30, 1.
    for layout in ("missing", "smooth-outer"):
        archive = course_archive(COURSE, layout)
        design = archive["geometry"]
        placement = archive["placements"]["j08"]
        walls = ShuttleClearance(placement["cones"], design, wall_records=placement.get("wall_cones"))
        for end, start in START_STATIONS.items():
            apex = np.argmin(np.linalg.norm(points - design["landmarks"][end + "_apex"], axis=1))
            # Include both approaches, ending several metres past the return mouth.
            local = points[np.abs(stations - stations[apex]) < 14.]
            pose = start_pose(COURSE, start, 0., 0.)
            prefix = [dict(truth_xy_yaw=pose, plant=dict(speed_m_per_s=0., steering_rad=0.), sequence=1)]
            for traversal in (local, local[::-1]):
                for lookahead in LOOKAHEADS:
                    path = SurveyedPassage(traversal, walls, pose, speed, fps)
                    _, r = survey_drive(path, design, prefix, speed, PARAMS.pursuit.max_steering_rad, fps,
                                        circle_radius=lookahead)
                    visit = r["visit"]
                    assert visit["end"] == end
                    row = r["minimum_swept_row_margin_m"]
                    flange = r["minimum_swept_body_to_cone_flange_m"]
                    trials.append(dict(layout=layout, start_station_m=start, end=end, entry_arm=visit["entry_arm"],
                                       exit_arm=visit["exit_arm"], legal_return=visit["legal_return"],
                                       lookahead_m=lookahead, minimum_swept_row_margin_m=row,
                                       minimum_swept_body_to_cone_flange_m=flange, time_to_mouth_s=r["time_to_mouth_s"],
                                       clear_return=bool(visit["legal_return"] and min(row, flange) > 0)))
    identities = {(r["layout"], r["end"], r["entry_arm"], r["lookahead_m"]) for r in trials}
    assert len(identities) == len(trials) == 48
    return dict(reference="Surveyed path fed directly to deployed pure pursuit; bypasses cone estimation, planning and pan.",
                course=COURSE, cruise_m_per_s=speed, control_hz=fps, plant="limited", trials=trials)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.output.write_text(json.dumps(run(), indent=2, allow_nan=False) + "\n")
