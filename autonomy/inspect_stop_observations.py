#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Associate the controller's accepted cone points to the survey after a drive."""
import argparse
from collections import Counter, deque
import json
import math
from pathlib import Path

from recorded_schema import decode_record

from courses import get_course
from evaluate import SurveyProjection


def station_group(delta):
    if 0 <= delta <= 6:
        return "next_0_to_6m"
    if abs(delta) > 8:
        return "more_than_8m"
    return "remaining"


def associate(row, course, projection):
    x, y, yaw = row["truth_xy_yaw"]
    c, s = math.cos(yaw), math.sin(yaw)
    station, _ = projection.project(x, y)
    identified = {}
    rejected = Counter()
    for forward, left in row["observations"]:
        xy = (x + c*forward - s*left, y + s*forward + c*left)
        nearest = sorted((math.dist(xy,(cone.x,cone.y)),cone.id,cone) for cone in course.cones)[:2]
        residual, key, cone = nearest[0]
        if residual > .10:
            rejected["outside_radius"] += 1
            continue
        if nearest[1][0] - residual < .05:
            rejected["ambiguous"] += 1
            continue
        if key in identified:
            rejected["duplicate"] += 1
            if identified[key]["residual_m"] <= residual:
                continue
        delta = cone.station_m - station
        if course.closed:
            delta = math.remainder(delta, course.length_m)
        identified[key] = dict(id=key,side=cone.side,delta_station_m=delta,
                               group=station_group(delta),residual_m=residual)
    return dict(sequence=row["sequence"],vehicle_station_m=station,
                accepted_observation_count=len(row["observations"]),rejected=dict(rejected),
                cones=sorted(identified.values(),key=lambda v:v["delta_station_m"]))


def command_evidence(row,course,projection):
    """Associate the actual filter states whose IDs supplied the selected path."""
    policy = row["policy"]
    cone_estimates = {cone_estimate["cone_id"]:cone_estimate for cone_estimate in policy["cone_estimates"]}
    gates = policy["gate_cone_ids"]
    boundary = policy.get("boundary_cone_ids",[])
    used = sorted({key for gate in gates for key in gate} | set(boundary))
    matches = {}
    for key in used:
        cone_estimate = cone_estimates[key]
        evidence = associate(dict(row,observations=[cone_estimate["xy"]]),course,projection)
        matches[key] = dict(cone_estimate_xy=cone_estimate["xy"],unseen_s=cone_estimate["unseen_s"],
                            survey_cone=evidence["cones"][0] if evidence["cones"] else None,
                            rejected=evidence["rejected"])
    return dict(sequence=row["sequence"],detector_matched=row["detector_matched"],input_fresh=row["input_fresh"],
                odometry_valid=row["vo"]["valid"],path_mode=policy["path_mode"],gate_cone_ids=gates,
                boundary_cone_ids=boundary,cone_estimate_associations=matches,observations=associate(row,course,projection))


def inspect(run, window=100):
    run = Path(run)
    settings = decode_record((run/"setup.json").read_text())["settings"]
    course = get_course(settings["course"], settings.get("cone_layout", "authored"))
    projection = SurveyProjection(course)
    verdict = decode_record((run/"verification.json").read_text())
    departure = verdict.get("first_departure")
    previous_command = departure["previous_command"]["sequence"] if departure else None
    contact_command = None
    tail = deque(maxlen=window)
    first_stop = None
    stopped = 0
    healthy = 0
    with (run/"frames.jsonl").open() as stream:
        for row in map(decode_record,stream):
            if row["sequence"] == previous_command:
                contact_command = command_evidence(row,course,projection)
            if row["command"]["speed_m_per_s"] == 0.:
                if not stopped:
                    first_stop = row
                tail.append(row)
                stopped += 1
                healthy += int(row["detector_matched"] and row["input_fresh"] and row["vo"]["valid"])
            else:
                first_stop = None
                tail.clear()
                stopped = healthy = 0
    result = dict(run=run.name,course=course.name,ring_length_m=course.length_m if course.closed else None,
                  scope="Consecutive zero-speed commands at end of recording; observations use capture-time chassis truth",
                  association_radius_m=.10,minimum_runner_up_gap_m=.05,
                  stops_with_fresh_exact_detector_and_valid_odometry=healthy,trailing_stop_frames=stopped)
    if departure:
        if contact_command is None:
            raise ValueError("Departure command absent from frames.jsonl")
        result.update(first_departure=departure,departure_command_evidence=contact_command)
    if not stopped:
        return result
    samples = [associate(r,course,projection) for r in tail]
    counts = [Counter((o["group"],o["side"]) for o in frame["cones"]) for frame in samples]
    result.update(first_stopped_frame=associate(first_stop,course,projection), final_frame=samples[-1],
                  window_frames=len(samples),window_start_sequence=samples[0]["sequence"],
                  per_frame_unique_count_range={group:{side:[min(c[group,side] for c in counts),
                                                             max(c[group,side] for c in counts)]
                                                       for side in ("left","right")}
                                                for group in ("next_0_to_6m","more_than_8m","remaining")},
                  window_rejected={reason:sum(frame["rejected"].get(reason,0) for frame in samples)
                                   for reason in ("outside_radius","ambiguous","duplicate")})
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__,epilog=(
        "Each frame counts a surveyed ID once, keeping the nearest accepted point. "
        "Station differences use the shortest signed arc on closed courses. "
        "The next 6 m includes both endpoints. Nonlocal means more than 8 m either way."))
    parser.add_argument("run",type=Path)
    parser.add_argument("--window",type=int,default=100,help="number of final stopped frames to inspect")
    args = parser.parse_args()
    if args.window < 1:
        parser.error("--window must be positive")
    print(json.dumps(inspect(args.run,args.window),indent=2,allow_nan=False))
