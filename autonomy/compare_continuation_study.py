#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Compare matched native drives up to the assigned course goal, including continuation episodes."""
import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import tomllib

from recorded_schema import current_profile_bytes, decode_record

import numpy as np

from compare_preferred_lookahead import scope_and_goal
from compare_uturn_lookaheads import matched_conditions
from courses import get_course
from run_continuation_study import DEFAULT_OUTPUT, checked_run
from split_sensor import fixture_clearances, motion_samples
from split_score import Scene
from stress_series.shuttle import ShuttleClearance, ShuttleProgress
from variable_s import ROOT, SHUTTLE, course_archive, course_scene
from verify_policy import REAR_X


def shuttle_score(rows, cfg, native):
    survey = course_archive(cfg["course"], cfg["cone_layout"])
    placement = survey["placements"][cfg["course"].rsplit("-", 1)[1]]
    tracker = ShuttleProgress(survey["geometry"])
    poses, directions, bounds = motion_samples(rows, cfg["fps"], cfg["plant"])
    substeps = (len(poses)-1) // (len(rows)-1)
    for i, pose in enumerate(poses):
        tracker.update(*pose)
        if tracker.round_trip:
            break
    if tracker.round_trip != native["completed_round_trip"]:
        raise ValueError("Substep round-trip score disagrees with native result")
    walls = ShuttleClearance(placement["cones"], survey["geometry"], wall_records=placement.get("wall_cones"))
    margins = fixture_clearances(poses[:i+1], directions[:i+1], bounds[:i], walls, walls.cones)
    row, flange = margins["minimum_swept_row_margin_m"], margins["minimum_swept_body_to_cone_flange_m"]
    return dict(goal_reached=tracker.round_trip, clear_completion=tracker.round_trip and min(row, flange) > 0,
        progress_m=float(np.linalg.norm(np.diff(poses[:i+1, :2], axis=0), axis=1).sum()),
        minimum_swept_row_margin_m=row, minimum_swept_cone_flange_margin_m=flange,
        goal_time_s=i/(cfg["fps"]*substeps) if tracker.round_trip else None,
        course_detail=dict(**tracker.summary(), placement_seed=placement["seed"], physical_cones=len(placement["cones"]),
                           layout=cfg["cone_layout"])), i//substeps+1


def episodes(rows):
    out = []
    for i, row in enumerate(rows):
        plan = row["policy"]
        if plan["path_mode"] != "path_continuation" or row["command"]["speed_m_per_s"] <= 0.:
            continue
        seq = row["sequence"]
        if not out or out[-1]["last_sequence"]+1 != seq:
            out.append(dict(first_sequence=seq, source=plan["continuation_source_mode"], peak_age_s=0.,
                            start_xy_yaw=row["truth_xy_yaw"], start_plant_speed_m_per_s=row["plant"]["speed_m_per_s"],
                            traveled_m=0.,
                            peak_speed_m_per_s=0., peak_residual_m=0., min_current_anchors=len(plan["continuation_current_ids"])))
        e = out[-1]
        e["last_sequence"] = seq
        e["peak_speed_m_per_s"] = max(e["peak_speed_m_per_s"], row["command"]["speed_m_per_s"])
        e["peak_age_s"] = max(e["peak_age_s"], plan["continuation_age_s"])
        e["peak_residual_m"] = max(e["peak_residual_m"], plan["continuation_match_residual_m"])
        e["min_current_anchors"] = min(e["min_current_anchors"], len(plan["continuation_current_ids"]))
        if i+1 < len(rows):
            e["next_capture"] = rows[i+1]["policy"]["path_mode"] if rows[i+1]["command"]["speed_m_per_s"] > 0. else "stop"
            e["end_xy_yaw"] = rows[i+1]["truth_xy_yaw"]
            e["end_plant_speed_m_per_s"] = rows[i+1]["plant"]["speed_m_per_s"]
            e["traveled_m"] += math.dist(row["truth_xy_yaw"][:2], e["end_xy_yaw"][:2])
        else:
            e["next_capture"] = "end_of_scored_window"
            e["end_xy_yaw"] = row["truth_xy_yaw"]
            e["end_plant_speed_m_per_s"] = row["plant"]["speed_m_per_s"]
    return out


def analyze(entry):
    folder = ROOT / entry["run"]
    setup = checked_run(folder, entry["arguments"], entry["arm"])
    cfg = setup["settings"]
    v = decode_record((folder / "verification.json").read_text())
    profile = tomllib.loads(current_profile_bytes((folder / "policy_parameters.toml").read_bytes()).decode())
    scene = str(course_scene(cfg["course"], cfg["cone_layout"]).relative_to(ROOT))
    if hashlib.sha256((ROOT/scene).read_bytes()).hexdigest() != setup["source_sha256"][scene]:
        raise ValueError(f"Survey for {folder} changed")
    with (folder / "frames.jsonl").open() as stream:
        rows = [decode_record(line) for line in stream]
    if len(rows) != cfg["frames"] or any(r["sequence"] != i for i, r in enumerate(rows, 1)):
        raise ValueError("Incomplete frame log")
    if cfg["course"] in SHUTTLE:
        metric, n = shuttle_score(rows, cfg, v)
    else:
        metric, n, _, _ = scope_and_goal(entry, cfg, rows, v)
    scope = rows[:n]
    if entry["case"].startswith("fork") and metric["goal_reached"]:
        survey = course_archive(cfg["course"], cfg["cone_layout"])
        level = cfg["course"].rsplit("-", 1)[1]
        scene_ref = Scene(level, "mirrored" if cfg["mirror_course"] else "authored", survey=survey).ref
        x, y, yaw = scope[-1]["truth_xy_yaw"]
        rear = np.array([[x+REAR_X*math.cos(yaw), y+REAR_X*math.sin(yaw)]])
        metric["course_detail"]["full_window_progress_m"] = metric["progress_m"]
        metric["progress_m"] = float(scene_ref.stations(rear)[0] - v["start_station_m"])
    events = episodes(scope)
    stop_onsets = [b["sequence"] for a, b in zip(scope, scope[1:]) if a["command"]["speed_m_per_s"] > 0. and b["command"]["speed_m_per_s"] == 0.]
    last_moving = max((r["sequence"] for r in scope if r["command"]["speed_m_per_s"] > 0), default=0)
    fields = ("case", "mode", "arm", "run", "policy_sha256", "policy_parameters_sha256")
    metric.update({key:entry[key] for key in fields}, frames=len(rows), scored_captures=n,
        new_stop_sequences=stop_onsets, parked_at_finish_s=(n - last_moving)/cfg["fps"],
        driving_commands_by_mode=dict(Counter(r["policy"]["path_mode"] for r in scope if r["command"]["speed_m_per_s"] > 0.)),
        actual_continuation_captures=sum(e["last_sequence"]-e["first_sequence"]+1 for e in events),
        continuation_episodes=events, continuation_parameters=profile.get("continuation"),
        scene_sha256=setup["source_sha256"][scene],
        native_failed_checks=[key for key, passed in v["checks"].items() if not passed],
        first_invalid_decision=(v.get("invalid_decision_sequences") or [None])[0],
        invalid_native_decision_count=len(v["invalid_decision_sequences"]) if "invalid_decision_sequences" in v else None,
        native_checks=v["checks"],
        fresh_captures=sum(row["input_fresh"] for row in rows),
        valid_motion_since_first=sum(row["motion_used"]["valid"] for row in rows[1:]),
        final_xy_yaw=scope[-1]["truth_xy_yaw"], final_reason=scope[-1]["policy"]["reason"])
    if events:
        limits = profile["continuation"]
        if any(e["peak_age_s"] > limits["max_duration_s"]+1e-9 or e["peak_speed_m_per_s"] > limits["max_speed_m_per_s"]+1e-9
               or e["min_current_anchors"] < 2 or e["peak_residual_m"] > limits["max_residual_m"]+1e-9 for e in events):
            raise ValueError(f"Continuation bound failed in {folder}")
    if entry["case"].startswith("single-row-"):
        side, = {cone.side for cone in get_course(entry["case"]).cones}
        moving = [r["policy"] for r in scope if r["command"]["speed_m_per_s"] > 0.]
        metric.update(physical_row_side=side,
            false_bilateral_frames=sum(p["path_mode"]=="bilateral_delaunay" for p in moving),
            wrong_single_side_frames=sum(p["path_mode"]=="single_boundary" and p["boundary_side"]!=side for p in moving))
    cfg_basis, effective, hashes, *system = matched_conditions(setup, profile)
    effective.pop("continuation", None)
    # The general camera-study matcher varies this setting. Here it must match too.
    effective["pursuit"] = profile["pursuit"]
    hashes.pop("autonomy/policy.py")
    hashes.pop("cone_policy/policy.py", None)
    # This exact driver revision adds only the two-line cache reset on a zero issued
    # command when continuation is enabled. All other driver revisions must match.
    driver = hashes["autonomy/drive.py"]
    metric["driver_sha256"] = driver
    if driver == "3af76e2970e10a968867e0e08847ec42359caf1a3f7ddecaad20d523042f80e8":
        hashes["autonomy/drive.py"] = "5a165fb9834d42bbe44056f7b598fc05ee39bf6f5f593f560eb035e602e1a248"
    survey_hashes = {path:digest for path, digest in setup["source_sha256"].items() if path.startswith("scenarios/")}
    basis = (cfg_basis, setup["spawn_base_xy_yaw"], setup["source_sha256"][scene], effective, hashes, survey_hashes, system)
    poses = np.asarray([r["truth_xy_yaw"] for r in scope])
    return metric, basis, poses


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--input", type=Path, default=DEFAULT_OUTPUT)
    opts = parser.parse_args()
    pairs = []
    for path in sorted(opts.input.glob("*-enabled.json")):
        baseline = path.with_name(path.name.removesuffix("-enabled.json") + "-baseline.json")
        if not baseline.is_file():
            raise ValueError(f"Missing baseline for {path}")
        off, before, baseline_poses = analyze(decode_record(baseline.read_text()))
        on, after, enabled_poses = analyze(decode_record(path.read_text()))
        if before != after:
            raise ValueError(f"Configuration, vehicle, pan, detector, timing, VIO, or scene mismatch in {path}")
        previous_limits = off["continuation_parameters"]
        if previous_limits and {**previous_limits, "enabled":True} != on["continuation_parameters"]:
            raise ValueError(f"The paired continuation parameters also differ on a limit in {path}")
        prefix = None
        if on["continuation_episodes"]:
            seq = on["continuation_episodes"][0]["first_sequence"]
            if seq <= len(baseline_poses):
                diff = enabled_poses[:seq] - baseline_poses[:seq]
                end = on["continuation_episodes"][0]["last_sequence"] + 1
                prefix = dict(first_switch_sequence=seq, at_switch_pose_difference_m=float(np.linalg.norm(diff[-1, :2])),
                    at_switch_heading_difference_deg=math.degrees(abs(math.remainder(diff[-1, 2], 2*math.pi))),
                    max_pose_difference_through_switch_m=float(np.linalg.norm(diff[:, :2], axis=1).max()))
                if end <= min(len(baseline_poses), len(enabled_poses)):
                    prefix["baseline_travel_during_first_enabled_episode_m"] = float(
                        np.linalg.norm(np.diff(baseline_poses[seq-1:end, :2], axis=0), axis=1).sum())
        pairs.append(dict(case=on["case"], mode=on["mode"], matched_by_capture_before_switch=prefix,
                          baseline=off, enabled=on))
        print(f"{on['case']} {on['mode']}: {off['progress_m']:.2f} -> {on['progress_m']:.2f} m; "
              f"{on['actual_continuation_captures']} continuation captures; "
              f"goal {on['goal_reached']}; row {on['minimum_swept_row_margin_m']:.3f} m", flush=True)
    report = dict(method="Matched closed-loop Isaac Sim 6.2 drives, native D455 stereo/depth and detector, screened VIO, "
        "30 Hz, 1 m/s cruise ceiling, limited actuators, 1 m independent pursuit-preview pan. Baseline is disabled. "
        "Pre-existing control logs were reused except for the regular and reseeded dense shuttle placements. "
        "The scope ends at the first goal or the capture limit. Shuttle progress is midpoint travel; the fork and single-row "
        "courses use surveyed longitudinal progress. Shuttle margins end at the first goal; fork margins use the native full "
        "capture window. A fork goal requires a single occupied branch. Each record retains native verifier failures, "
        "including checks whose evaluation requires reaching a section beyond the vehicle's stopping point.",
        pairs=pairs)
    opts.output.parent.mkdir(parents=True, exist_ok=True)
    temporary = opts.output.with_suffix(".tmp")
    temporary.write_text(json.dumps(report, indent=2, allow_nan=False)+"\n")
    temporary.replace(opts.output)


if __name__ == "__main__":
    main()
