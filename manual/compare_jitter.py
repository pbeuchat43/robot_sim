#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Score frame-to-frame motion of stationary surveyed cones in a recorded manual session."""
import argparse
from collections import defaultdict
import json
import math
from pathlib import Path
import statistics
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "autonomy"))
from tracks import cones_for_rows, get_track
from report import ground_interval, rows


def identify(positions, predicted, cone_ids, pose, cones):
    """Keep one unambiguous, freshly measured point per physical cone at this exposure."""
    x, y, yaw = pose["x_m"], pose["y_m"], pose["yaw_rad"]
    c, s = math.cos(yaw), math.sin(yaw)
    matches_by_survey_cone = defaultdict(list)
    for (forward, left), is_prediction, local_cone_id in zip(positions, predicted, cone_ids, strict=True):
        if is_prediction:
            continue
        wx, wy = x + c*forward - s*left, y + s*forward + c*left
        nearest = sorted((math.hypot(wx-cone.x, wy-cone.y), cone.id) for cone in cones)
        distance, cone_id = nearest[0]
        if distance <= .10 and nearest[1][0] - distance >= .05:
            matches_by_survey_cone[cone_id].append(((wx, wy), local_cone_id))
    return {cone_id: values[0] for cone_id, values in matches_by_survey_cone.items() if len(values) == 1}


def stats_mm(values):
    if not values:
        return None
    ordered = sorted(v * 1000 for v in values)
    idx = .95 * (len(ordered)-1)
    low = math.floor(idx)
    p95 = ordered[low] + (idx-low) * (ordered[math.ceil(idx)]-ordered[low])
    return dict(median=statistics.median(ordered), p95=p95,
                rms=math.sqrt(statistics.mean(v*v for v in ordered)))


def compare(folder):
    settings = json.loads((folder / "setup.json").read_text())["settings"]
    if settings["pipeline"] != "filtered":
        raise ValueError("The session must contain filtered cone observations")
    poses = {r["sequence"]: r for r in rows(folder, "render")}
    # Earlier sessions recorded a single course only in setup.json.
    courses = {seq: pose.get("course", settings["course"]) for seq, pose in poses.items()}
    # A live reload may change the physical rows on the same surveyed course.
    layouts = {seq: (courses[seq], pose.get("cone_rows", "both")) for seq, pose in poses.items()}
    surveys = {layout: cones_for_rows(get_track(layout[0]), layout[1]) for layout in set(layouts.values())}
    matched = defaultdict(dict)
    for packet in rows(folder, "perception"):
        view, seq = packet["event"], packet["sequence"]
        if view not in ("raw", "filtered") or packet["status"] != "ok":
            continue
        pose = poses[seq]
        if pose["acquisition_ns"] != packet["acquisition_ns"]:
            raise ValueError(f"Capture identity mismatch in {view} packet {seq}")
        if pose.get("pickup_phase") not in (None, "brake"):
            continue  # The ground-plane survey comparison assumes a level chassis.
        points = packet["points"]
        matched[seq][view] = identify(points, packet.get("predicted", [False]*len(points)),
                                      packet.get("cone_ids", [None]*len(points)), pose, surveys[layouts[seq]])

    ids = set()
    raw, filtered = [], []
    for seq, current in matched.items():
        previous = matched.get(seq-1, {})
        if set(current) != {"raw", "filtered"} or set(previous) != set(current):
            continue
        if layouts[seq] != layouts[seq-1] or not ground_interval(poses[seq-1], poses[seq]):
            continue
        if any(poses[seq].get(k, 0) != poses[seq-1].get(k, 0) for k in ("odometry_epoch", "policy_reset_id")):
            continue
        common = (current["raw"].keys() & previous["raw"].keys()
                  & current["filtered"].keys() & previous["filtered"].keys())
        for cone in common:
            before, previous_id = previous["filtered"][cone]
            after, current_id = current["filtered"][cone]
            if previous_id == current_id:
                filtered.append(math.dist(after, before))
                raw.append(math.dist(current["raw"][cone][0], previous["raw"][cone][0]))
                ids.add((courses[seq], cone))
    visited = list(dict.fromkeys(courses.values())) or [settings["course"]]
    return dict(course=visited[0] if len(visited) == 1 else None, courses=visited,
                max_center_distance_m=.10, minimum_runner_up_gap_m=.05,
                unique_surveyed_cones=len(ids), matched_consecutive_pairs=len(raw),
                raw_world_displacement_mm=stats_mm(raw), filtered_world_displacement_mm=stats_mm(filtered))


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("session", type=Path)
    cli.add_argument("--output", type=Path)
    args = cli.parse_args()
    summary = json.dumps(compare(args.session), indent=2, allow_nan=False) + "\n"
    if args.output is not None:
        args.output.write_text(summary)
    print(summary, end="")
