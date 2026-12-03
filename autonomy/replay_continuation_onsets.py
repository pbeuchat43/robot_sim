#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Test the bounded path continuation on independently matched recorded stop onsets."""
import argparse
import ast
import copy
import hashlib
import inspect
import json
import math
from pathlib import Path
import sys
import textwrap
from unittest.mock import patch

from recorded_schema import current_profile_bytes, decode_record

import numpy as np

import policy
from audit_continuation_controls import fixture
from evaluate import replay_steps
from policy_parameters import PARAMETER_BYTES
from split_sensor import fixture_clearances, geometry
from variable_s import ROOT

POLICY_SHA256 = hashlib.sha256(Path(policy.__file__).read_bytes()).hexdigest()


def compare(observed, expected):
    categorical = ("path_mode", "reason", "boundary_cone_ids", "state")
    actual_edges = [sorted(edge) for edge in observed["gate_cone_ids"]]
    expected_edges = [sorted(edge) for edge in expected["gate_cone_ids"]]
    return (all(observed.get(k) == expected.get(k) for k in categorical)
            and actual_edges == expected_edges
            and np.allclose(observed["path"], expected["path"], atol=1e-8, rtol=0)
            and all(abs(observed[k] - expected[k]) <= 1e-8 for k in ("speed_m_per_s", "steering_rad")))


def probe(planner, args):
    follow = policy.SupportedPath.follow
    result = dict(saved_path=planner.supported_path is not None)
    source, start = inspect.getsourcelines(follow)
    guards = {}
    for node in ast.walk(ast.parse(textwrap.dedent("".join(source)))):
        if isinstance(node, ast.If):
            for statement in node.body:
                if isinstance(statement, ast.Return) and ast.unparse(statement.value) == "None":
                    guards[start+statement.lineno-1] = ast.unparse(node.test)

    def trace(frame, event, arg):
        if frame.f_code is follow.__code__:
            if event == "return" and arg is None:
                result["rejected_by"] = guards[frame.f_lineno]
                if "clear_pursuit_arc" in result["rejected_by"]:
                    state = frame.f_locals
                    path, points = state["path"], state["positions"]
                    result["target_found"] = state["target"] is not None
                    result["body_sweep_clear"] = policy.clear_pursuit_arc(
                        state["steer"], state["sweep_distance"], points)
                    result["blocked_segments"] = [
                        i for i, (a, b) in enumerate(zip(path, path[1:]))
                        if np.linalg.norm(b-a) > 1e-9 and not policy.clear_segment(a, b, points)]
            return trace
        return None

    def observe(saved, d, dt, speed, measurements, cone_estimates, lookahead, sweep_distance, **diagnostics):
        prior = {i: policy.rotation(-d[2]) @ (xy-d[:2]) for i, xy in saved.anchors.items()}
        current = {t.cone_id:t for t in cone_estimates}
        ids = sorted(prior.keys() & current.keys() & measurements.keys())
        result.update(previous_path_mode=saved.mode, anchor_ids=sorted(prior), matched_ids=ids,
                      matched_sides=sorted({saved.sides[i] for i in ids}),
                      max_predicted_anchor_residual_m=max((math.dist(measurements[i], prior[i]) for i in ids), default=None),
                      max_posterior_std_m=max((math.sqrt(np.linalg.eigvalsh(current[i].covariance)[-1]) for i in ids), default=None))
        previous_trace = sys.gettrace()
        sys.settrace(trace)
        try:
            return follow(saved, d, dt, speed, measurements, cone_estimates, lookahead, sweep_distance, **diagnostics)
        finally:
            sys.settrace(previous_trace)

    with patch.object(policy.SupportedPath, "follow", observe):
        decision = planner.step(**args)
    result.update(action=decision["path_mode"], speed_m_per_s=decision["speed_m_per_s"], steering_rad=decision["steering_rad"])
    return decision, result


def one_command_then_brake(row, command, cfg, course_fixture):
    """Actuate just this command for one capture, then brake to rest with zero steering."""
    fps = cfg["fps"]
    poses = [row["truth_xy_yaw"]]
    state = row["plant"].copy()
    bounds = []
    for i in range(5 * fps):
        wanted = command if i == 0 else dict(speed_m_per_s=0., steering_rad=0.)
        sample = dict(truth_xy_yaw=poses[-1], plant=state, command=wanted)
        for _, pose, speed, steer, ds, curvature in replay_steps(sample, fps, cfg["plant"]):
            poses.append(pose)
            bounds.append(.5 * abs(ds) * (1 + geometry.BODY_RADIUS * abs(curvature)))
        if speed == 0.:
            break
        state = dict(speed_m_per_s=speed, steering_rad=steer)
    else:
        raise ValueError("Single-command probe failed to come to rest")
    poses = np.array(poses)
    return fixture_clearances(poses, geometry.unit_vector(poses[:,2]), np.array(bounds), *course_fixture)


def evaluate(record):
    run = ROOT / record["run"]
    settings = decode_record((run / "setup.json").read_text())["settings"]
    saved_profile = (run / "policy_parameters.toml").read_bytes()
    if (settings["vio_motion"] != "screened" or settings["auto_recover"] or settings["command_delay_ms"]
            or settings["plant"] != "limited" or current_profile_bytes(saved_profile) != PARAMETER_BYTES):
        raise ValueError(f"Unexpected controls or profile in {run}")
    points = {x["first_sequence"]: x["captures"] for x in record["controls"]["stopped_after_driving"]}
    end = max(points) if points else record["control_exposures"]
    args = dict(speed_m_per_s=settings["speed_m_per_s"], adaptive=settings["adaptive"], offset_mode=settings["offset_mode"])
    base = policy.Policy(**args, continuation_enabled=False)
    trial = policy.Policy(**args, continuation_enabled=True)
    course_fixture = fixture(settings) if points else None
    events, changes, stopped_before_driving = [], [], 0
    driven, previous = False, None
    with (run / "frames.jsonl").open() as stream:
        for row in map(decode_record, stream):
            seq, recorded, motion = row["sequence"], row["policy"], row["motion_used"]
            inputs = dict(delta=motion["delta"] if motion["valid"] else None, observations=row["observations"],
                          dt=recorded["control_dt_s"])
            baseline = base.step(**inputs)
            if not compare(baseline, recorded):
                raise ValueError(f"Baseline disagrees with capture {seq} of {run}")
            if seq in points:
                candidate, event = probe(trial, inputs)
                event.update(sequence=seq, recorded_stopped_captures=points[seq])
                if not event["saved_path"] and previous["path_mode"] == "single_boundary":
                    row_ids = previous["boundary_cone_ids"]
                    event["preceding_row_cone_estimates"] = [
                        dict(cone_id=t["cone_id"], observation_count=t["observation_count"], unseen_s=t["unseen_s"],
                             major_std_m=math.sqrt(np.linalg.eigvalsh(t["covariance"])[-1]))
                        for t in previous["cone_estimates"] if t["cone_id"] in row_ids]
                event["baseline_brake"] = one_command_then_brake(row, baseline, settings, course_fixture)
                event["candidate_one_capture_then_brake"] = one_command_then_brake(row, candidate, settings, course_fixture)
                events.append(event)
            else:
                candidate = trial.step(**inputs)
            if not compare(candidate, baseline):
                if seq not in points or candidate["path_mode"] != "path_continuation":
                    raise ValueError(f"Unexpected change at capture {seq} of {run}")
                changes.append(seq)
                # Discard the hypothetical branch. The recorded camera/IMU next came from the baseline.
                trial = copy.deepcopy(base)
                trial.continuation_enabled = True
            if not driven and baseline["speed_m_per_s"] == 0:
                stopped_before_driving += 1
            driven |= baseline["speed_m_per_s"] > 0
            previous = baseline
            if seq == end:
                break
    if seq != end or len(events) != len(points):
        raise ValueError(f"Missing exposure in {run}")
    return dict(case=record["case"], mode=record["mode"], run=run.name,
                published_task_exposures=record["control_exposures"], matched_prefix_captures=end,
                stopped_before_first_motion=stopped_before_driving, stop_onsets=len(points), activations=changes,
                rejections=[i for i in points if i not in changes], events=events)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--suite", type=Path, default=ROOT / "docs/preferred-lookahead-study/results.json")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    cases = {"round-trip", "fork-gap3", "fork-gap3-approach", "full-s-gap3",
             "single-row-left", "single-row-right", "single-row-irregular"}
    runs = [r for r in decode_record(args.suite.read_text())["runs"] if r["case"] in cases]
    profile = ROOT / runs[0]["run"] / "policy_parameters.toml"
    if current_profile_bytes(profile.read_bytes()) != PARAMETER_BYTES:
        from policy_parameters import select_recorded_profile_for_cli
        select_recorded_profile_for_cli(profile.parent)
    results = []
    for record in runs:
        result = evaluate(record)
        print(result["case"], result["mode"], "activated", result["activations"], "rejected", result["rejections"],
              file=sys.stderr, flush=True)
        results.append(result)
    output = dict(method="Exact baseline replay through each published drive-to-stop onset, or through the "
        "published finish for runs with no onset. Run both constructors on identical archived inputs. "
        "Discard each changed command and restore the verified baseline state before evaluating later episodes. "
        "Each swept-clearance probe executes one proposed command from the logged pose and actuators, then brakes "
        "to rest. It does not predict future sensor feedback or assess full-course success.",
        source_sha256=POLICY_SHA256,
        archived_profile_sha256=hashlib.sha256(profile.read_bytes()).hexdigest(),
        continuation_parameters=policy.PARAMS.continuation._asdict(), runs=results)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(output, indent=2, allow_nan=False) + "\n")
