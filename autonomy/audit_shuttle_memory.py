#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
r"""Replay screened-VIO shuttle recordings and explain the first persistent support loss.

Reproduce the original paired audit from the robot_sim directory with

    .local/export-tools/venv/bin/python autonomy/audit_shuttle_memory.py \
        --output docs/path-continuation-study/shuttle-evidence.json \
        .local/runs/autonomy-20261130T150842Z-zyi0tt7t \
        .local/runs/autonomy-20261130T150842Z-9tghh0nw
"""
import argparse
from dataclasses import replace
import gzip
import hashlib
import json
import math
import os
from pathlib import Path
from unittest.mock import patch

from recorded_schema import decode_record, replay_profile_path

import numpy as np

from _installed_policy import bootstrap, policy_source
from archived_policy import load_archived_module
from variable_s import DESIGNS, course_archive

SHUTTLE_BASELINE = DESIGNS / "policy-before-continuation.py.gz"


def file_bytes(path):
    data = path.read_bytes()
    return gzip.decompress(data) if path.suffix == ".gz" else data


def digest(path):
    return hashlib.sha256(file_bytes(path)).hexdigest()


def load_policy(source, runs):
    profile = runs[0] / "policy_parameters.toml"
    for run in runs:
        setup = decode_record((run / "setup.json").read_bytes())
        if digest(source) != setup["policy_sha256"]:
            raise ValueError(f"Source differs from archive {run}. Supply the archived --policy-source.")
        if digest(profile) != setup["policy_parameters_sha256"] or digest(run / profile.name) != digest(profile):
            raise ValueError(f"Archived policy parameter profiles differ for {run}")
    os.environ["CONE_POLICY_PARAMETERS"] = str(replay_profile_path(profile))
    bootstrap()
    return load_archived_module(source, "cone_policy.shuttle_baseline_policy")


def first_persistent_stop(run):
    last_driving = None
    with (run / "frames.jsonl").open() as stream:
        for row in map(decode_record, stream):
            if row["policy"]["speed_m_per_s"] > 0:
                last_driving = row["sequence"]
        if last_driving is None or last_driving == row["sequence"]:
            raise ValueError(f"{run} has no terminal stop following a driving command")
    return last_driving + 1


def survey_matches(policy, row, cone_estimate, cones):
    x, y, yaw = row["truth_xy_yaw"]
    world = policy.rotation(yaw) @ cone_estimate["xy"] + (x, y)
    ranked = sorted((math.dist(cone["xy"], world), index) for index, cone in enumerate(cones))
    return [dict(row=cones[i]["row"], index=cones[i]["index"], residual_m=distance)
            for distance, i in ranked[:2]]


def gate_signature(gates):
    return [sorted(gate) for gate in gates]


def describe_path(decision, seq, rear_x):
    path = np.asarray(decision["path"])
    return dict(sequence=seq, mode=decision["path_mode"], path_xy_m=path.tolist(),
                endpoint_distance_from_axle_m=math.dist(path[-1], (rear_x, 0.)),
                path_arclength_m=float(np.linalg.norm(np.diff(path, axis=0), axis=1).sum()),
                row_ids=decision.get("boundary_cone_ids", []), row_side=decision.get("boundary_side"),
                gates=gate_signature(decision["gate_cone_ids"]), speed_m_per_s=decision["speed_m_per_s"])


def probe(policy, planner, args, last, bilateral, row, cones, latest):
    associations, candidates = {}, []
    associate, bilateral_evidence = policy.associate, policy.bilateral_evidence
    prior_sides = planner.sides.copy()

    def record_assignment(cone_estimates, observations):
        pairs = associate(cone_estimates, observations)
        for i, j in pairs:
            point, noise = observations[j]
            predicted, covariance = cone_estimates[i]
            residual = point - predicted
            associations[planner.cone_estimates[i].cone_id] = dict(current_observation_xy_m=point.tolist(),
                innovation_m=float(np.linalg.norm(residual)),
                mahalanobis_squared=float(residual @ np.linalg.solve(covariance + noise, residual)))
        return pairs

    def inspect_evidence(path, gates, cone_estimates, **checks):
        result = bilateral_evidence(path, gates, cone_estimates, **checks)
        by_id = {t.cone_id: t for t in cone_estimates}
        sides = {"left": set(), "right": set()}
        for j, (u, v) in enumerate(gates, start=1):
            tangent = np.subtract(path[min(j+1,len(path)-1)], path[j-1])
            normal = np.array([-tangent[1], tangent[0]])
            left, right = (u, v) if (by_id[u].mean-by_id[v].mean) @ normal > 0 else (v, u)
            sides["left"].add(left)
            sides["right"].add(right)
        fresh = {side: sorted(i for i in ids if by_id[i].unseen <= policy.FRESH_ROW_S)
                 for side, ids in sides.items()}
        stale = sorted(i for i in set.union(*sides.values()) if by_id[i].unseen > policy.FRESH_ROW_S)
        # Isolate the age predicate on copies. The resulting decision cannot enter planner state.
        accepted_if_aged_as_fresh = []
        for cone_id in stale:
            copy = [replace(t, unseen=0.) if t.cone_id == cone_id else t for t in cone_estimates]
            if bilateral_evidence(path, gates, copy, **checks) is not None:
                accepted_if_aged_as_fresh.append(cone_id)
        signature = gate_signature(gates)
        candidates.append(dict(accepted=result is not None, gates=signature,
            same_ordered_undirected_gates_as_last_bilateral=signature == bilateral["gates"],
            path_xy_m=np.asarray(path).tolist(), endpoint_distance_from_axle_m=math.dist(path[-1], (policy.REAR_X, 0.)),
            row_ids={side: sorted(ids) for side, ids in sides.items()}, fresh_ids=fresh,
            would_pass_evidence_if_only_this_cone_estimate_were_fresh=accepted_if_aged_as_fresh))
        return result

    with patch.object(policy, "associate", record_assignment), patch.object(policy, "bilateral_evidence", inspect_evidence):
        decision = planner.step(**args)
    ids = set(last["row_ids"])
    for candidate in candidates:
        ids.update(i for edge in candidate["gates"] for i in edge)
    details, other_observations = [], []
    for t in decision["cone_estimates"]:
        i = t["cone_id"]
        if i in ids:
            latest_seq = row["sequence"] if t["unseen_s"] == 0 else latest.get(i)
            details.append(dict(**t, major_std_m=math.sqrt(np.linalg.eigvalsh(t["covariance"])[-1]),
                last_observed_sequence=latest_seq, previous_side=prior_sides.get(i),
                current_assignment=associations.get(i), nearest_two_survey_cones=survey_matches(policy, row, t, cones)))
        elif t["unseen_s"] == 0:
            other_observations.append(dict(cone_id=i, xy_m=t["xy"]))
    motion = args["delta"]
    carried = (np.asarray(last["path_xy_m"])-motion[:2]) @ policy.rotation(-motion[2]).T
    return decision, dict(observations_in_base_m=args["observations"], candidates=candidates, cone_estimates=details,
        other_currently_observed_cone_estimates=other_observations, transported_previous_path_xy_m=carried.tolist(),
        transported_endpoint_distance_from_axle_m=math.dist(carried[-1], (policy.REAR_X, 0.)),
        motion_source=row["motion_used"]["source"], motion_delta=motion)


def inspect(policy, run):
    sequence = first_persistent_stop(run)
    setup = decode_record((run / "setup.json").read_bytes())
    settings = setup["settings"]
    if settings["odometry"] != "vio" or settings["vio_motion"] != "screened" or settings["auto_recover"]:
        raise ValueError(f"{run} requires another replay input path")
    planner = policy.Policy(settings["speed_m_per_s"], settings["adaptive"], offset_mode=settings["offset_mode"])
    name = settings["course"]
    survey = course_archive(name, settings["cone_layout"])
    cones = survey["placements"][name.rsplit("-", 1)[1]]["cones"]
    intervals, latest = [], {}
    last, bilateral = None, None
    with (run / "frames.jsonl").open() as stream:
        for row in map(decode_record, stream):
            seq, expected, motion = row["sequence"], row["policy"], row["motion_used"]
            args = dict(delta=motion["delta"] if motion["valid"] else None, observations=row["observations"],
                        dt=expected["control_dt_s"])
            if seq == sequence:
                decision, captured = probe(policy, planner, args, last, bilateral, row, cones, latest)
            else:
                decision = planner.step(**args)
            keys = ("path_mode", "reason", "boundary_cone_ids", "state")
            if (any(decision.get(k) != expected.get(k) for k in keys)
                    or gate_signature(decision["gate_cone_ids"]) != gate_signature(expected["gate_cone_ids"])
                    or not np.allclose(decision["path"], expected["path"], atol=1e-8, rtol=0)
                    or any(abs(decision[k] - expected[k]) > 1e-8 for k in ("speed_m_per_s", "steering_rad"))):
                raise ValueError(f"Replay differs in {run} at capture {seq}")
            if seq >= sequence - 2 * settings["fps"]:
                mode = decision["path_mode"]
                if intervals and mode == intervals[-1]["mode"]:
                    intervals[-1]["last_sequence"] = seq
                else:
                    intervals.append(dict(mode=mode, first_sequence=seq, last_sequence=seq))
            if seq == sequence:
                return dict(run=run.name, course=name, adaptive=settings["adaptive"], stop_sequence=sequence,
                    verified_decision_count=seq, fresh_row_limit_s=policy.FRESH_ROW_S,
                    boundary_max_unseen_s=policy.BOUNDARY.max_unseen_s, min_fresh_per_side=policy.ROWS.min_fresh_per_side,
                    mode_history_last_two_seconds=intervals, last_bilateral=bilateral, last_supported=last,
                    rejection=decision["reason"], **captured)
            for t in decision["cone_estimates"]:
                if t["unseen_s"] == 0:
                    latest[t["cone_id"]] = seq
            if decision["path_mode"] != "none" and seq >= sequence - 2 * settings["fps"]:
                last = describe_path(decision, seq, policy.REAR_X)
                if last["mode"] == "bilateral_delaunay":
                    bilateral = last
    raise ValueError(f"No stop found in {run}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", nargs="+", type=Path, help="Original Isaac Sim run directories")
    parser.add_argument("--policy-source", type=Path, default=SHUTTLE_BASELINE,
                        help="Exact policy source (.py or .py.gz); defaults to the archived shuttle baseline")
    parser.add_argument("--output", type=Path, required=True)
    options = parser.parse_args()
    options.policy_source = policy_source(options.policy_source)
    policy = load_policy(options.policy_source, options.run)
    report = dict(policy_sha256=digest(options.policy_source),
                  profile_sha256=digest(options.run[0] / "policy_parameters.toml"),
                  axes="Recorded base coordinates in metres, x forward, y left. Previous sides +1 left and -1 right.",
                  truth_use="The two nearest surveyed cone centres are ranked only after replay, for evaluation.",
                  runs=[inspect(policy, run) for run in options.run])
    options.output.parent.mkdir(parents=True, exist_ok=True)
    options.output.write_text(json.dumps(report, allow_nan=False, indent=2) + "\n")
