# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Offline split-course scoring from the native rendered drive's capture and actuator logs."""
import json
import math
from pathlib import Path
import sys

from recorded_schema import decode_record

import numpy as np

from variable_s import DESIGNS, SHUTTLE, VARIABLE_S, course_archive
sys.path.insert(0, str(DESIGNS))
from split_score import Scene, Decisions, relative_branch, state_change, summary
import closed_loop as geometry
from evaluate import audit_command_timing, check_odometry_inputs, follows_command, replay_steps, state_matches
from plant import Pose
from verify_policy import REAR_X, validate_boundary_history, validate_decision


def motion_samples(rows, fps, mode):
    """Replay actuator subarcs and bound the motion of any point on the vehicle body."""
    positions = [rows[0]["truth_xy_yaw"]]
    half_travel = []
    for row in rows[:-1]:
        for _,pose,_,_,distance,curvature in replay_steps(row,fps,mode):
            positions.append(pose)
            half_travel.append(.5*abs(distance)*(1.+geometry.BODY_RADIUS*abs(curvature)))
    poses=np.asarray(positions)
    directions=geometry.unit_vector(poses[:,2])
    bounds=np.asarray(half_travel)
    return poses, directions, bounds


def swept_minimum(values, bounds):
    values = np.asarray(values)
    present = np.isfinite(values[:-1]) & np.isfinite(values[1:])
    if not np.any(present):
        return None
    return float((np.minimum(values[:-1],values[1:])-bounds)[present].min())


def motion_clearances(rows, scene, fps, mode):
    poses, directions, bounds = motion_samples(rows, fps, mode)
    flanges, outer, divider, stations, offsets = [], [], [], [], []
    for start in range(0,len(poses),128):
        centers=poses[start:start+128,:2]
        dirs=directions[start:start+128]
        s,signed,wall=scene.branch_samples(centers,dirs)
        flanges.extend(geometry.cone_gaps(centers,dirs,scene.cones))
        left=geometry.wall_gaps(centers,dirs,scene.rows["left outer"],scene.hand)[1]
        right=geometry.wall_gaps(centers,dirs,scene.rows["right outer"],-scene.hand)[1]
        outer.extend(np.minimum(left,right))
        divider.extend(np.abs(wall))
        stations.extend(s)
        offsets.extend(signed)
    occupancy=[]
    for s,off in zip(stations,offsets):
        if 22.5<=s<=35.5 and np.isfinite(off):
            state_change(occupancy,"upper" if scene.hand*off>0 else "lower",s)
    return dict(minimum_swept_body_to_cone_flange_m=swept_minimum(flanges, bounds),
                minimum_swept_outer_row_margin_m=swept_minimum(outer, bounds),
                minimum_swept_divider_margin_m=swept_minimum(divider, bounds),occupancy=occupancy,
                max_station_m=float(max(stations)),end_station_m=float(stations[-1]))


def fixture_clearances(poses, directions, bounds, walls, cones):
    row_gaps, flange_gaps = [], []
    for start in range(0, len(poses), 128):
        centers = poses[start:start+128, :2]
        headings = directions[start:start+128]
        row_gaps.extend(walls.wall_distances(centers, headings))
        flange_gaps.extend(geometry.cone_gaps(centers, headings, cones))
    return dict(minimum_swept_body_to_cone_flange_m=swept_minimum(flange_gaps, bounds),
                minimum_swept_row_margin_m=swept_minimum(row_gaps, bounds),
                sampled_row_intersection=bool(np.any(np.asarray(row_gaps)<=0.)))


def score(run, expected, fps, name):
    run=Path(run)
    with (run/"frames.jsonl").open() as stream:
        rows=[decode_record(line) for line in stream]
    if len(rows)<2:
        raise ValueError("At least two frames required to score")
    setup=decode_record((run/"setup.json").read_text())
    cfg=setup["settings"]
    if name in VARIABLE_S:
        from stress_series.shuttle import RowClearance, surveyed_walls
        from variable_s import evaluate_variable_s
        result = evaluate_variable_s(run, expected, fps, name, rows=rows, write_result=False)
        survey = course_archive(name, cfg.get("cone_layout","authored"))
        placement = survey["placements"][name.rsplit("-",1)[1]]
        records = placement["cones"]
        walls = RowClearance(surveyed_walls(placement.get("wall_cones",records), survey["geometry"]).values())
        poses, directions, bounds = motion_samples(rows, fps, cfg["plant"])
        result.update(fixture_clearances(poses, directions, bounds, walls, np.array([c["xy"] for c in records])))
        result["checks"].update(reached_finish_gate=result["furthest_station_m"]>=85.25,
                                positive_swept_row_margin=result["minimum_swept_row_margin_m"]>0,
                                positive_swept_flange_margin=result["minimum_swept_body_to_cone_flange_m"]>0)
        result["passed"] = all(result["checks"].values())
        (run/"verification.json").write_text(json.dumps(result,indent=2,allow_nan=False)+"\n")
        return result
    mode=cfg["odometry"]
    odom_ok,odom=check_odometry_inputs(rows,mode,fps,True,setup.get("imu_profile",{}),cfg["camera_model"],
                                            motion_filter_version=setup.get("motion_filter_version",0), pan_config=cfg,
                                            pan_truth_path=run/"pan-truth.jsonl")
    timing_ok,_=audit_command_timing(rows,fps,cfg.get("command_delay_ms",0.))
    matched=sum(r["detector_matched"] for r in rows)
    fresh=sum(r["input_fresh"] for r in rows)
    valid=sum(r["vo"]["valid"] for r in rows[1:])
    invalid=[r["sequence"] for i,r in enumerate(rows) if not validate_decision(
        r,cfg["speed_m_per_s"],cfg["adaptive"],1/fps,mode,rows[i-1]["command"]["speed_m_per_s"] if i else 0.,
        policy_sha256=setup.get("policy_sha256"))]
    checks=dict(complete=len(rows)==expected and all(r["sequence"]==i for i,r in enumerate(rows,1)),
                fresh_exact_detections=matched==fresh==len(rows),odometry_inputs=odom_ok,
                valid_motion=mode=="off" or valid>=.9*(len(rows)-1),
                command_timing=timing_ok,independent_steering=not invalid,boundary_history=validate_boundary_history(rows,mode),
                actuator_replay=state_matches(rows[0],cfg["plant"],0.,0.) and all(follows_command(a,b,fps,cfg["plant"]) for a,b in zip(rows,rows[1:])))
    common = dict(course=name, frames=len(rows), camera_model=cfg["camera_model"], odometry_mode=mode,
                  offset_mode=cfg["offset_mode"], initial_lateral_offset_m=cfg["initial_y_m"],
                  exact_detector_results=matched, fresh_results=fresh, valid_motion_increments=valid,
                  imu_registered_samples=odom.get("imu_registered_samples"), odometry_input_evidence=odom,
                  invalid_decision_sequences=invalid, policy_sha256=setup["policy_sha256"])
    if name in SHUTTLE:
        from stress_series.shuttle import ShuttleClearance, ShuttleProgress
        survey = course_archive(name, cfg.get("cone_layout","authored"))
        placement = survey["placements"][name.rsplit("-",1)[1]]
        progress = ShuttleProgress(survey["geometry"])
        geometry_check = ShuttleClearance(placement["cones"], survey["geometry"], wall_records=placement.get("wall_cones"))
        poses, directions, bounds = motion_samples(rows, fps, cfg["plant"])
        clearance = fixture_clearances(poses, directions, bounds, geometry_check, geometry_check.cones)
        for pose in poses:
            progress.update(*pose)
        trip = progress.summary()
        checks.update(completed_round_trip=trip["completed_round_trip"],
                      positive_swept_flange_margin=clearance["minimum_swept_body_to_cone_flange_m"]>0,
                      positive_swept_row_margin=clearance["minimum_swept_row_margin_m"]>0)
        result = dict(passed=all(checks.values()), checks=checks, **common, **trip, **clearance,
                      last_reason=rows[-1]["policy"]["reason"])
        (run/"verification.json").write_text(json.dumps(result,indent=2,allow_nan=False)+"\n")
        return result
    level=name.split("-")[-1]
    orientation="mirrored" if cfg.get("mirror_course",False) else "authored"
    scene=Scene(level,orientation,match_tolerance_m=.15,ambiguity_m=.05,survey=course_archive(name, cfg.get("cone_layout","authored")))
    timeline=Decisions()
    frames=np.array([r["truth_xy_yaw"] for r in rows])
    rear=frames[:,:2]+REAR_X*geometry.unit_vector(frames[:,2])
    stations=scene.ref.stations(rear)
    first_stop=None
    for row,pose,station in zip(rows,frames,stations):
        policy=row["policy"]
        # Score the command sent after the sensor interlock.
        if policy["state"]=="driving" and row["command"]["speed_m_per_s"]==0:
            policy=dict(policy,state="stopped",reason="input_interlock",steering_rad=0.)
        timeline.observe(scene,policy,Pose(*pose),float(station),row["sequence"])
        if policy["state"]=="stopped" and timeline.started and first_stop is None:
            first_stop=dict(sequence=row["sequence"],station_m=float(station),reason=policy["reason"])
    sweep=motion_clearances(rows,scene,fps,cfg["plant"])
    occupied=sweep["occupancy"]
    branch=occupied[0]["value"] if occupied else None
    near_plans=timeline.plans
    tracked_branch=bool(branch and near_plans and all(e["value"]==branch for e in near_plans))
    measured=summary(timeline.measured)
    remembered=summary(timeline.remembered)
    checks.update(reached_finish_gate=sweep["max_station_m"]>=48.7,one_branch=len(occupied)==1,
                near_plan_matches_driven_branch=tracked_branch,valid_gate_geometry=not timeline.bad,
                passage_width=bool(measured and abs(measured["median_m"]-1)<=.20 and not timeline.width_above_midpoint),
                real_two_row_rejoin=bool(timeline.verified_merge),
                positive_swept_flange_margin=sweep["minimum_swept_body_to_cone_flange_m"]>0,
                positive_swept_outer_margin=sweep["minimum_swept_outer_row_margin_m"]>0,
                positive_swept_divider_margin=(sweep["minimum_swept_divider_margin_m"] or 0)>0)
    errors=np.asarray(timeline.width_errors)
    result=dict(passed=all(checks.values()),checks=checks,**common,orientation=orientation,
                start_station_m=float(stations[0]),**sweep,
                branch_authored=branch,branch_driver_relative=relative_branch(branch,scene.hand),
                near_planned_branches=near_plans, supported_outer_merge=timeline.verified_merge,
                first_drive_sequence=timeline.initial_first_drive,first_stop_after_motion=first_stop,
                last_reason=rows[-1]["policy"]["reason"],policy_modes=dict(timeline.modes),
                peak_fork_command_step_deg=timeline.fork_jump,peak_merge_command_step_deg=timeline.merge_jump,
                divided_zone_gate_types=dict(timeline.gate_types),gate_or_path_violations=dict(timeline.bad),
                first_violation_station_m=timeline.first_bad,midsection_measured_width=measured,
                midsection_remembered_width=remembered,midsection_actual_passage_width=summary(timeline.actual_width),
                midsection_measured_minus_physical_width=(dict(samples=len(errors),median_signed_m=float(np.median(errors)),
                    p95_absolute_m=float(np.percentile(np.abs(errors),95))) if len(errors) else None),
                midsection_frames_width_at_least_1_5m=timeline.width_above_midpoint,
                wide_gate_recovery_frames=len(timeline.wide_recovery_stations))
    (run/"verification.json").write_text(json.dumps(result,indent=2,allow_nan=False)+"\n")
    return result


if __name__=="__main__":
    folder=Path(sys.argv[1])
    from policy_parameters import select_recorded_profile_for_cli
    select_recorded_profile_for_cli(folder)
    cfg=decode_record((folder/"setup.json").read_text())["settings"]
    if len(sys.argv)>2:
        score(folder,int(sys.argv[2]),int(sys.argv[3]),sys.argv[4])
    else:
        score(folder,cfg["frames"],cfg["fps"],cfg["course"])
