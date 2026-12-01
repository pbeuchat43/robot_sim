#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Replay a shuttle's recorded planner inputs and probe clearance or lookahead on one frame."""
import argparse
import copy
import hashlib
import json
import math
from pathlib import Path
from unittest.mock import patch

from recorded_schema import decode_record

import numpy as np

import policy
from policy_parameters import select_recorded_profile_for_cli
from variable_s import course_archive


def describe_path(row, decision, cones):
    result = {"mode": decision["path_mode"], "reason": decision["reason"],
              "candidate_gate_count": decision["candidate_gate_count"], "best_path_update_count": decision["best_path_update_count"]}
    if decision["path_mode"] != "single_boundary":
        return result
    cone_estimates = decision["cone_estimates"]
    points = np.array([t["xy"] for t in cone_estimates])
    path = np.array(decision["path"])
    distances = []
    for a, b in zip(path, path[1:]):
        segment = b - a
        fraction = np.clip((points - a) @ segment / (segment @ segment), 0., 1.)
        distances.append(np.linalg.norm(points - a - fraction[:, None] * segment, axis=1))
    segment, obstacle = np.unravel_index(np.argmin(distances), np.shape(distances))
    obstacle_id = cone_estimates[obstacle]["cone_id"]
    cone_ids = decision["boundary_cone_ids"]
    x, y, yaw = row["truth_xy_yaw"]
    associations = {}
    for cone_estimate in cone_estimates:
        if cone_estimate["cone_id"] in [*cone_ids, obstacle_id]:
            world = policy.rotation(yaw) @ cone_estimate["xy"] + (x, y)
            closest = min(cones, key=lambda cone: math.dist(cone["xy"], world))
            associations[cone_estimate["cone_id"]] = {"nearest_row": closest["row"], "index": closest["index"],
                                         "center_residual_m": math.dist(closest["xy"], world)}
    result.update(row_cone_ids=cone_ids, fresh_row_cone_ids=decision["fresh_boundary_ids"],
                  target_xy_m=decision["target"], checked_body_sweep_m=decision["footprint_sweep_m"],
                  segment_endpoints_m=path[segment:segment + 2].tolist(), nearest_cone_id=obstacle_id,
                  nearest_segment_distance_m=float(distances[segment][obstacle]), survey_matches=associations)
    return result


def probe_lookaheads(planner, inputs, radii):
    """Change only the fixed radius on one capture and inspect the same fitted row at other radii."""
    if planner.adaptive:
        raise ValueError("Lookahead replay requires a fixed-lookahead recording")
    boundary_solver = policy.single_boundary
    target_function = "preferred_pursuit" if hasattr(policy, "preferred_pursuit") else "pursuit"
    pursuit = getattr(policy, target_function)
    trials, boundary_paths, evaluated = [], {}, {}
    for radius in radii:
        evaluated[radius] = []

        def observed_boundary(cone_estimates, sides, lookahead, **kwargs):
            def observed_pursuit(path, lookahead):
                if path is not kwargs["previous"]:
                    evaluated[radius].append(np.asarray(path).tolist())
                return pursuit(path, lookahead)

            with patch.object(policy, target_function, observed_pursuit):
                return boundary_solver(cone_estimates, sides, lookahead, **kwargs)

        with patch.object(policy, "LOOKAHEAD", radius), patch.object(policy, "single_boundary", observed_boundary):
            decision = copy.deepcopy(planner).step(**inputs)
        trials.append(dict(lookahead_m=radius, mode=decision["path_mode"], reason=decision["reason"],
                           candidate_gate_count=decision["candidate_gate_count"], best_path_update_count=decision["best_path_update_count"],
                           selected_boundary_ids=decision.get("boundary_cone_ids", [])))
        if decision["path_mode"] == "single_boundary":
            key = (tuple(decision["boundary_cone_ids"]), decision["boundary_side"])
            boundary_paths[key] = decision["path"]

    chains = []
    for (ids, side), path in boundary_paths.items():
        targets = []
        for radius in radii:
            steer, point = pursuit(path, radius)
            sample = dict(lookahead_m=radius, evaluated_by_single_boundary=path in evaluated[radius],
                          target_xy_m=point, steering_rad=steer,
                          effective_lookahead_m=None if point is None else math.dist((policy.REAR_X, 0.), point))
            if hasattr(policy.BOUNDARY, "max_target_lateral_fraction"):
                limit = radius * policy.BOUNDARY.max_target_lateral_fraction
                sample.update(max_abs_lateral_m=limit, lateral_margin_m=None if point is None else limit-abs(point[1]))
            targets.append(sample)
        chains.append(dict(cone_ids=list(ids), side=side, fitted_path_xy_m=path, targets=targets))
    return dict(trials=trials, selected_chains=chains)


def inspect(run, sequence, probe_clearance, radii=None):
    setup = decode_record((run / "setup.json").read_text())
    settings = setup["settings"]
    if hashlib.sha256(Path(policy.__file__).read_bytes()).hexdigest() != setup["policy_sha256"]:
        raise ValueError("Recorded policy source hash differs from the current policy")
    if settings["odometry"] != "vio" or settings["vio_motion"] != "screened" or settings["auto_recover"]:
        raise ValueError("This replay requires screened VIO and disabled reposition recovery")
    planner = policy.Policy(settings["speed_m_per_s"], settings["adaptive"], offset_mode=settings["offset_mode"])
    name = settings["course"]
    survey = course_archive(name, settings["cone_layout"])
    cones = survey["placements"][name.rsplit("-", 1)[1]]["cones"]
    result = dict(run=run.name, probe_sequence=sequence, segment_clearance_m=policy.MIN_CONE_CLEARANCE,
                  probe_segment_clearance_m=probe_clearance)
    with (run / "frames.jsonl").open() as stream:
        for row in map(decode_record, stream):
            seq = row["sequence"]
            expected = row["policy"]
            motion = row["motion_used"]
            inputs = dict(delta=motion["delta"] if motion["valid"] else None, observations=row["observations"],
                          dt=expected["control_dt_s"])
            if seq == sequence:
                probe = copy.deepcopy(planner)
            decision = planner.step(**inputs)
            if (decision["path_mode"] != expected["path_mode"] or not np.array_equal(decision["gate_cone_ids"], expected["gate_cone_ids"])
                    or decision.get("boundary_cone_ids") != expected.get("boundary_cone_ids")
                    or not np.allclose(decision["path"], expected["path"], atol=1e-8, rtol=0)):
                raise ValueError(f"Archived planner decision differs at sequence {seq}")
            if seq == sequence - 1:
                result["previous_capture"] = describe_path(row, decision, cones)
            if seq == sequence:
                result["recorded_capture"] = describe_path(row, decision, cones)
                if radii:
                    return dict(run=str(run), sequence=seq, verified_replay_frames=seq,
                                recorded_lookahead_m=expected["lookahead_m"], recorded_mode=expected["path_mode"],
                                accepted_observation_count=expected["accepted_observation_count"],
                                **probe_lookaheads(probe, inputs, radii))
                # This intervention changes only the segment clearance on this exposure.
                with patch.object(policy, "MIN_CONE_CLEARANCE", probe_clearance):
                    alternate = probe.step(**inputs)
                result["probe_capture"] = describe_path(row, alternate, cones)
                return result
    raise ValueError(f"Recording ended before sequence {sequence}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--sequence", type=int, default=348, help="Frozen capture to probe (default 348)")
    parser.add_argument("--probe-clearance-m", type=float, default=0.19998,
                        help="One-exposure minimum segment-to-cone-center distance (default 0.19998 m)")
    parser.add_argument("--probe-lookaheads", nargs="+", type=float, metavar="M",
                        help="Replay these preferred radii on the chosen capture and export one-sided targets")
    args = parser.parse_args()
    if args.sequence < 2 or not math.isfinite(args.probe_clearance_m) or args.probe_clearance_m <= 0:
        parser.error("Require sequence >= 2 and a finite positive probe clearance")
    if args.probe_lookaheads and not all(math.isfinite(r) and r > 0 for r in args.probe_lookaheads):
        parser.error("Lookahead radii must be finite and positive")
    select_recorded_profile_for_cli(args.run)
    print(json.dumps(inspect(args.run, args.sequence, args.probe_clearance_m, args.probe_lookaheads),
                     indent=2, allow_nan=False))
