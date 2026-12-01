# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Transport the last supported row at the first archived shuttle stop, then score a hypothetical arc.

Run from robot_sim with the export-tools venv. The JSON separates capture evidence from survey-only
checks. Samples describe a constant steering arc from the stop capture, not a simulated recovery.
"""
import argparse
import json
import math
from pathlib import Path

from recorded_schema import decode_record

import numpy as np
from scipy.spatial import KDTree

from policy import REAR_X, WHEELBASE, clear_pursuit_arc, preferred_pursuit, rotation
from variable_s import ROOT, course_archive
import closed_loop as geometry
from stress_series.shuttle import ShuttleClearance


def first_row_loss(run):
    previous = None
    with (run / "frames.jsonl").open() as stream:
        for row in map(decode_record, stream):
            if (previous and previous["policy"]["path_mode"] == "single_boundary"
                    and row["policy"]["reason"] == "insufficient_forward_corridor"):
                return previous, row
            previous = row
    raise ValueError(f"No loss of a previously supported row in {run}")


def minimum_cone_distance(path, points):
    gaps = []
    for a,b in zip(path,path[1:]):
        v = b-a
        fraction = np.clip((points-a) @ v / (v@v),0.,1.)
        gaps.append(np.linalg.norm(points-(a+fraction[:,None]*v),axis=1).min())
    return min(gaps)


def sampled_arc(steer, target, pose, cones, walls):
    rear = np.array([REAR_X,0.])
    k = math.tan(steer)/WHEELBASE
    angle = 2*math.atan2(target[1],target[0]-REAR_X)
    distance = angle/k if abs(k)>1e-10 else math.dist(rear,target)
    stations = np.linspace(0.,distance,151)
    headings = stations*k
    # sinc handles zero steering without a division by curvature.
    travel = np.column_stack((stations*np.sinc(headings/math.pi),
                              stations*np.sin(headings/2)*np.sinc(headings/(2*math.pi))))
    world_rear = (rear+travel) @ rotation(pose[2]).T + pose[:2]
    directions = geometry.unit_vector(headings+pose[2])
    centers = world_rear + geometry.MID*directions
    def distances(values):
        return dict(at_capture_m=values[0], minimum_sampled_m=np.min(values), at_target_m=values[-1])
    return dict(steering_rad=steer, rear_arc_m=distance, pose_samples=len(stations),
                body_to_surveyed_boundary=distances(walls.wall_distances(centers,directions)),
                body_to_cone_flange=distances(geometry.cone_gaps(centers,directions,cones)))


def audit(manifest):
    run_meta = decode_record(manifest.read_text())
    run = ROOT/run_meta["run"]
    settings = decode_record((run/"setup.json").read_text())["settings"]
    if (settings["course"],settings["cone_layout"]) != ("double-turnaround-j08","smooth-outer"):
        raise ValueError(f"The J08 smooth-outer shuttle survey does not match {run}")
    source,current = first_row_loss(run)
    p = source["policy"]
    motion = current["motion_used"]
    if not motion["valid"]:
        raise ValueError("The stop capture has no selected relative motion")
    delta = np.array(motion["delta"])
    trans = rotation(delta[2])
    rear = [REAR_X,0.]
    transported = (np.asarray(p["path"][1:])-delta[:2]) @ trans
    first = next(i for i,v in enumerate(transported) if v[0]>REAR_X)
    path = np.vstack((rear,transported[first:]))
    cone_estimates = {t["cone_id"]:t for t in current["policy"]["cone_estimates"]}
    previous = {t["cone_id"]:t for t in p["cone_estimates"]}
    pose = np.array(current["truth_xy_yaw"])
    records = course_archive(settings["course"],settings["cone_layout"])
    placement = records["placements"]["j08"]
    cones = np.array([c["xy"] for c in placement["cones"]])
    tree = KDTree(cones)
    walls = ShuttleClearance(placement["cones"],records["geometry"],wall_records=placement.get("wall_cones"))
    observed, surveyed = [], []
    for i in p["boundary_cone_ids"]:
        old,now = previous[i],cone_estimates[i]
        predicted = (np.asarray(old["xy"])-delta[:2]) @ trans
        raw = np.asarray(current["observations"])
        nearest = np.linalg.norm(raw-predicted,axis=1).min() if len(raw) else None
        observed.append(dict(cone_id=i,observation_count=now["observation_count"],old_unseen_s=old["unseen_s"],unseen_s=now["unseen_s"],
                             principal_sigma_m=math.sqrt(np.linalg.eigvalsh(now["covariance"])[-1]),
                             min_distance_to_current_observation_m=nearest))
        landmark = np.asarray(now["xy"]) @ rotation(pose[2]).T + pose[:2]
        ds,idx = tree.query(landmark,k=2)
        cone = placement["cones"][int(idx[0])]
        surveyed.append(dict(cone_id=i,row=cone["row"],index=cone["index"],
                             nearest_residual_m=ds[0],runner_up_residual_m=ds[1]))
    positions = np.array([t["xy"] for t in cone_estimates.values()])
    steer,target = preferred_pursuit(path,current["policy"]["preferred_lookahead_m"])
    if target is None:
        raise ValueError("No target on the transported previous path")
    arc = sampled_arc(steer,target,pose,cones,walls)
    return dict(mode=run_meta["mode"],run=run_meta["run"],source_sequence=source["sequence"],
                stop_sequence=current["sequence"],capture_evidence=dict(
                    selected_ego_delta=delta.tolist(),support=observed,transported_path=path.tolist(),
                    endpoint_radius_m=math.dist(rear,path[-1]),
                    path_length_m=np.linalg.norm(np.diff(path,axis=0),axis=1).sum(),
                    min_centerline_to_cone_estimate_m=minimum_cone_distance(path,positions),
                    footprint_clear_on_arc_to_target=clear_pursuit_arc(steer,arc["rear_arc_m"],positions)),
                survey_only=dict(support=surveyed,hypothetical_arc_from_capture=arc))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifests",nargs="*",type=Path,
                        default=[ROOT/f".local/preferred-lookahead/round-trip-{mode}-1.json"
                                 for mode in ("fixed","adaptive")])
    args = parser.parse_args()
    print(json.dumps([audit(manifest) for manifest in args.manifests],allow_nan=False,indent=2))


if __name__ == "__main__":
    main()
