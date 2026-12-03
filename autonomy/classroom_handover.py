# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Scene and offline survey for the seed-24151 classroom boundary handover."""
from dataclasses import dataclass
from functools import lru_cache
import json
import math
from pathlib import Path

COURSE_NAME = "classroom-handover"
DIRECTORY = Path(__file__).resolve().parents[1] / "scenarios/course_designs/classroom_handover"
SURVEY_PATH = DIRECTORY / "survey.json"


def scene_path(layout):
    if layout not in ("authored", "paired"):
        raise ValueError(f"unsupported classroom handover layout {layout!r}")
    return DIRECTORY / f"{layout}.usda"


@dataclass(frozen=True)
class HandoverCourse:
    samples: tuple   # centre X, centre Y, tangent yaw, corridor width
    first_station_m: float
    station_step_m: float
    completion_station_m: float
    cones: tuple
    name = COURSE_NAME
    closed = False

    @property
    def centerline(self):
        return tuple(row[:2] for row in self.samples)

    def sample(self, station):
        f = max(0., min(len(self.samples)-1, (station-self.first_station_m)/self.station_step_m))
        i = min(int(f), len(self.samples)-2)
        return tuple(a+(f-i)*(b-a) for a,b in zip(self.samples[i], self.samples[i+1]))

    def pose(self, station):
        return self.sample(station)[:3]


@dataclass(frozen=True)
class SurveyCone:
    id: str
    side: str
    x: float
    y: float
    station_m: float


@lru_cache(maxsize=2)
def load_course(layout):
    scene_path(layout)
    data = json.loads(SURVEY_PATH.read_text())
    points = data["cones_xy_side_station"]
    if layout == "authored":
        points = points[:data["unpaired_cone_count"]]
    cones = tuple(SurveyCone(f"Cone{i:03d}", "left" if side > 0 else "right", x, y, station)
                  for i, (x, y, side, station) in enumerate(points))
    return HandoverCourse(tuple(map(tuple, data["centerline_xy_yaw_width"])), data["first_station_m"],
                          data["station_step_m"], data["goal_station_m"], cones)


def _body_margin(course, normals, index, x, y, yaw, corners):
    # Restrict projection to ±0.8 m around the previous centre station.
    nearby = range(max(0, index-32), min(len(course.samples), index+33))
    c, s = math.cos(yaw), math.sin(yaw)

    def project(a, b):
        px, py = x+a*c-b*s, y+a*s+b*c
        i = min(nearby, key=lambda k: (px-course.samples[k][0])**2 + (py-course.samples[k][1])**2)
        cx, cy, _, width = course.samples[i]
        nx, ny = normals[i]
        offset = (px-cx)*nx + (py-cy)*ny
        return i, offset, width/2 - abs(offset)

    center_index, offset, _ = project(0., 0.)
    return center_index, offset, min(project(a, b)[2] for a, b in corners)


def _flange_gap(cone, x, y, yaw, rear, front, half_width, radius):
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = cone.x-x, cone.y-y
    along, left = dx*c + dy*s, dy*c - dx*s
    return math.hypot(max(rear-along, 0., along-front), max(0., abs(left)-half_width))-radius


def score(course, rows, fps):
    """Measure centre and body corners at each capture and its preceding half-step.

    The first finish, >10 cm boundary excursion, or 7 s of zero commands ends the
    geometric trial. Cone flange/body contact is recorded separately.
    """
    from policy_parameters import PARAMS
    v = PARAMS.vehicle
    rear = -v.wheelbase_m / 2 - v.rear_overhang_m
    front = v.wheelbase_m / 2 + v.front_overhang_m
    corners = [(a, b) for a in (rear, front) for b in (-v.half_width_m, v.half_width_m)]
    normals = [(-math.sin(yaw), math.cos(yaw)) for _, _, yaw, _ in course.samples]
    index = round(-course.first_station_m / course.station_step_m)
    worst_margin = min_gap = math.inf
    contacts = set()
    stopped_captures = 0
    offsets = []
    first_departure = None
    outcome = "time_limit"
    previous = None
    for i, row in enumerate(rows):
        pose = row["truth_xy_yaw"]
        samples = [pose]
        if previous is not None:
            midpoint = ((previous[0]+pose[0])/2, (previous[1]+pose[1])/2,
                        previous[2]+math.remainder(pose[2]-previous[2], math.tau)/2)
            samples.insert(0, midpoint)
        for step, (x, y, yaw) in enumerate(samples):
            index, center_offset, margin = _body_margin(course, normals, index, x, y, yaw, corners)
            worst_margin = min(worst_margin, margin)
            for cone in course.cones:
                gap = _flange_gap(cone, x, y, yaw, rear, front, v.half_width_m, v.cone_radius_m)
                min_gap = min(min_gap, gap)
                if gap <= 0:
                    contacts.add(cone.id)
            if margin < -.10:
                when = row["simulation_time_s"]
                if previous is not None and step == 0:
                    when = (when + rows[i-1]["simulation_time_s"])/2
                first_departure = dict(sequence=row["sequence"], simulation_time_s=when, margin_m=margin)
                break
        previous = pose
        offsets.append(center_offset)
        station = course.first_station_m + index*course.station_step_m
        stopped_captures = stopped_captures+1 if row["command"]["speed_m_per_s"] == 0 else 0
        if first_departure:
            outcome = "departure"
        elif station >= course.completion_station_m:
            outcome = "finish"
        elif stopped_captures >= math.ceil(7*fps):
            outcome = "stalled"
        if outcome != "time_limit":
            break
    finish = dict(sequence=row["sequence"], simulation_time_s=row["simulation_time_s"]) if outcome == "finish" else None
    return dict(outcome=outcome, scored_through_sequence=row["sequence"], recorded_frames=len(rows),
                finish_crossing=finish,
                required_station_m=course.completion_station_m, station_m=station,
                minimum_body_boundary_margin_m=worst_margin, minimum_flange_gap_m=min_gap,
                contact_cone_ids=sorted(contacts), first_departure=first_departure), offsets
