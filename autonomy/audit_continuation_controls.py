#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Measure how far remembered steering alone would take the body at recorded stops."""
import argparse
import hashlib
import json
import math
from pathlib import Path

from recorded_schema import decode_record

import numpy as np

from evaluate import replay_steps
from split_sensor import fixture_clearances, geometry
from split_score import Scene
from stress_series.shuttle import RowClearance, ShuttleClearance, surveyed_walls
from variable_s import ROOT, SHUTTLE, SPLIT_REJOIN, course_archive, course_scene


def fixture(cfg):
    course, layout = cfg["course"], cfg["cone_layout"]
    level = course.rsplit("-", 1)[1]
    survey = course_archive(course, layout)
    placement = survey["placements"][level]
    cones = placement["cones"]
    if course in SPLIT_REJOIN:
        orientation = "mirrored" if cfg["mirror_course"] else "authored"
        scene = Scene(level, orientation, survey=survey)
        return RowClearance(scene.rows.values()), scene.cones
    if course in SHUTTLE:
        walls = ShuttleClearance(cones, survey["geometry"], wall_records=placement.get("wall_cones"))
        return walls, walls.cones
    walls = surveyed_walls(placement.get("wall_cones", cones), survey["geometry"])
    return RowClearance(walls.values()), np.array([cone["xy"] for cone in cones])


def rollout(row, next_row, previous_command, cfg, hold_s, walls, cones):
    """Integrate the limited plant on the same substep grid and measure until physical rest."""
    fps = cfg["fps"]
    pose, state = row["truth_xy_yaw"], dict(row["plant"])
    positions, bounds, travel = [pose], [], 0.
    frames = round(hold_s * fps)
    for frame in range(frames + 5 * fps):
        command = dict(speed_m_per_s=.2, steering_rad=previous_command["steering_rad"]) if frame < frames else dict(speed_m_per_s=0., steering_rad=0.)
        sample = dict(truth_xy_yaw=pose, plant=state, command=command)
        for _, pose, speed, steering, ds, curvature in replay_steps(sample, fps, cfg["plant"]):
            positions.append(pose)
            bounds.append(.5 * ds * (1 + geometry.BODY_RADIUS * abs(curvature)))
            travel += ds
        state = dict(speed_m_per_s=speed, steering_rad=steering)
        if not hold_s and frame == 0 and math.dist(pose, next_row["truth_xy_yaw"]) > 1e-7:
            raise ValueError("Counterfactual stop disagrees with the recorded next pose")
        if frame >= frames and speed == 0:
            break
    else:
        raise ValueError("Braking did not reach rest")
    positions = np.array(positions)
    clearance = fixture_clearances(positions, geometry.unit_vector(positions[:, 2]), np.array(bounds), walls, cones)
    return dict(hold_s=hold_s, rear_travel_to_rest_m=travel, **clearance)


def stop_rows(folder, requests):
    wanted = {number + offset for number in requests for offset in (-1, 0, 1)}
    selected = {}
    with (folder / "frames.jsonl").open() as stream:
        for number, line in enumerate(stream, 1):
            if number in wanted:
                row = decode_record(line)
                if number != row["sequence"]:
                    raise ValueError(f"{folder}: missing capture")
                selected[number] = row
                if len(selected) == len(wanted):
                    break
    return selected


def analyze(record):
    folder = ROOT / record["run"]
    setup = decode_record((folder / "setup.json").read_text())
    cfg = setup["settings"]
    holds = record["controls"]["stopped_after_driving"]
    result = dict(case=record["case"], mode=record["mode"], repeat=record["repeat"], run=record["run"],
                  control_exposures=record["control_exposures"], natural_drive_to_stop_events=len(holds), events=[])
    if not holds:
        return result
    if (cfg["command_delay_ms"] != 0 or cfg["plant"] != "limited" or cfg["fps"] != 30 or
            record["scene_sha256"] != hashlib.sha256(course_scene(cfg["course"], cfg["cone_layout"]).read_bytes()).hexdigest()):
        raise ValueError(f"{folder}: unexpected scene or plant configuration")
    walls, cones = fixture(cfg)
    selected = stop_rows(folder, [hold["first_sequence"] for hold in holds])
    for hold in holds:
        i = hold["first_sequence"]
        prev, row, after = (selected[k] for k in (i-1, i, i+1))
        if (prev["command"]["speed_m_per_s"] <= 0 or row["command"]["speed_m_per_s"] or
                row["policy"]["reason"] != "insufficient_forward_corridor" or not row["input_fresh"] or not row["motion_used"]["valid"]):
            raise ValueError(f"{folder}: unexpected onset on capture {i}")
        plan = prev["policy"]
        selected_ids = set(plan.get("boundary_cone_ids", ()))
        selected_ids.update(k for gate in plan["gate_cone_ids"] for k in gate)
        seen_now = {t["cone_id"] for t in row["policy"]["cone_estimates"] if t["unseen_s"] == 0}
        result["events"].append(dict(sequence=i, stopped_captures=hold["captures"],
            observations=row["policy"]["accepted_observation_count"], previous_mode=plan["path_mode"],
            previous_path_m=plan["path_length_m"], previous_target_radius_m=plan["lookahead_m"],
            previous_support_ids=len(selected_ids), previous_support_ids_seen_now=len(selected_ids & seen_now),
            starting_speed_m_per_s=row["plant"]["speed_m_per_s"], prior_steering_rad=prev["command"]["steering_rad"],
            rollouts=[rollout(row, after, prev["command"], cfg, t, walls, cones) for t in (0, .5, 1., 2.)]))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--input", type=Path, default=ROOT / "docs/preferred-lookahead-study/results.json")
    args = parser.parse_args()
    suite = decode_record(args.input.read_text())
    records = [analyze(record) for record in suite["runs"] if record["case"] != "circuit-2mps"]
    output = dict(method="Archived drive-to-stop transitions through each published task finish or timeout. "
        "At each fresh nominal geometry loss, use the actual pose and actuators at capture. Command 0.20 m/s "
        "with the last issued steering angle for the indicated duration, then zero speed and zero steering to rest. "
        "The zero-duration rollout reproduces the next recorded pose. Survey rows and physical cones score "
        "the entire rectangle on replayed actuator substeps; margins include an inter-sample motion bound. "
        "No new captures or policy updates are simulated after the log branches. These are open-loop stress probes "
        "of unconditional steering retention. Zero natural switches indicate no exposure to this decision.",
        input_sha256=hashlib.sha256(args.input.read_bytes()).hexdigest(), records=records)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(output, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
