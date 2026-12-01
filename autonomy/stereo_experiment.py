#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Render the recorded split trajectories under independent visual changes, or replay captured VIO inputs."""
import argparse
import hashlib
from itertools import islice
import json
import math
from pathlib import Path
import random

from recorded_schema import decode_record

import numpy as np

from pan_servo import recorded_pan_enabled, recorded_pan_pivot
from stereo_recording import read_pair, save_pair


def perturbed_positions(cones, rows):
    """Perturb longitudinal spacing only. Keep endpoints, cone order and signed lateral offsets."""
    rng = random.Random(6102)
    positions = [c["xy"] for c in cones]
    for row in rows:
        points = np.asarray(row["points"], dtype=float)
        direction = np.diff(points, axis=0)
        lengths = np.linalg.norm(direction, axis=1)
        stations = np.r_[0., np.cumsum(lengths)]
        ordered = sorted((c["station_m"], i) for i,c in enumerate(cones) if c["row"] == row["name"])
        for (prior,_), (here,i), (following,_) in zip(ordered, ordered[1:], ordered[2:]):
            s = here + rng.uniform(-.30, .30) * min(here-prior, following-here)
            j = np.clip(np.searchsorted(stations, s, side="right")-1, 0, len(lengths)-1)
            tangent = direction[j] / lengths[j]
            normal = np.array([-tangent[1], tangent[0]])
            if np.dot(normal, cones[i]["normal"]) < 0:
                normal = -normal
            p = points[j] + (s-stations[j])*tangent + (cones[i]["jitter_m"]+cones[i]["knock_m"])*normal
            positions[i] = p.tolist()
    return positions


def render(app, args):
    import omni.replicator.core as rep
    import omni.usd
    from pxr import Gf
    from render_drive import MIN_CAPTURE_SUBFRAMES, ROBOT, make_scene, mirror_split_scene, mono8, place
    from plant import Pose
    from render_sign import stream_header
    from variable_s import course_archive

    setup = decode_record((args.source/"setup.json").read_text())
    cfg = setup["settings"]
    if cfg["odometry"] != "vio" or cfg.get("camera_model") == "generic" or cfg.get("handling_event"):
        raise ValueError("fixed-pose experiment requires a planar calibrated VIO drive")
    if args.spacing == "perturbed" and cfg["course"] not in ("split-rejoin-clean", "split-rejoin-regular"):
        raise ValueError("the longitudinal spacing experiment requires a calibrated split/rejoin course")
    with (args.source/"frames.jsonl").open() as stream:
        first = decode_record(next(stream))
    cal = first["camera_calibration"]
    stage = omni.usd.get_context().get_stage()
    layout = cfg.get("cone_layout","authored")
    translation, rotation, cameras = make_scene(stage, cfg["course"], cfg["camera_model"], layout,
                                               pan_pivot_m=recorded_pan_pivot(args.source, setup))
    pan_angles = []
    if recorded_pan_enabled(cfg):
        # Re-render the optical scene at the physical mount angle that produced the IMU history.
        # The replayed estimator will independently use its logged capture-time estimate.
        with (args.source/"pan-truth.jsonl").open() as stream:
            for seq,line in enumerate(islice(stream,args.frames),1):
                truth = decode_record(line)
                if truth["sequence"] != seq or not math.isfinite(truth["pan_angle_rad"]):
                    raise ValueError(f"invalid pan truth for exposure {seq}")
                pan_angles.append(truth["pan_angle_rad"])
        if len(pan_angles) != args.frames:
            raise ValueError("incomplete pan truth for stereo re-render")
        pan_rotation = stage.GetPrimAtPath(ROBOT+"/front_camera_mount").GetAttribute("xformOp:rotateZ:pan")
        pan_rotation.Set(math.degrees(pan_angles[0]))
    if args.spacing == "perturbed":
        survey = course_archive(cfg["course"], layout)
        cones = survey["placements"][cfg["course"].split("-")[-1]]["cones"]
        moved = perturbed_positions(cones, survey["geometry"]["rows"])
        prims = sorted(stage.GetPrimAtPath("/World/Cones").GetChildren(), key=lambda prim: prim.GetName())
        if len(prims) != len(cones):
            raise ValueError("wrong number of cones in split scene")
        for prim,record,xy in zip(prims,cones,moved):
            attr = prim.GetAttribute("xformOp:translate")
            x,y,z = attr.Get()
            if math.dist((x,y), record["xy"]) > 1e-5:
                raise ValueError("survey and authored cone order disagree")
            attr.Set(Gf.Vec3d(*xy,z))
    if cfg.get("mirror_course"):
        mirror_split_scene(stage)
    if args.floor == "plain":
        from pxr import UsdGeom
        UsdGeom.Imageable(stage.GetPrimAtPath("/World/Surface")).MakeInvisible()
    eyes = []
    for camera,role in zip(cameras[1:], ("left","right")):
        expected = cal[role]
        size = (expected["width"], expected["height"])
        actual = stream_header(camera, size)
        if any(abs(expected[k]-actual[k]) > .001 for k in ("fx","fy","cx","cy")):
            raise ValueError("rerender intrinsics differ from drive")
        prod = rep.create.render_product(str(camera.GetPath()), size)
        color = rep.annotators.get("rgb")
        color.attach(prod)
        eyes.append((color,size))
    place(translation, rotation, Pose(*first["truth_xy_yaw"]))
    rep.orchestrator.set_capture_on_play(False)
    rep.orchestrator.step(rt_subframes=8, delta_time=0., wait_for_render=True)
    args.output.mkdir(parents=True, exist_ok=False)
    (args.output/"stereo").mkdir()
    keys = ("sequence","stereo_timestamp_ns","imu_samples","camera_calibration","imu_calibration","truth_xy_yaw","pan")
    count = 0
    with (args.source/"frames.jsonl").open() as original, (args.output/"frames.jsonl").open("w") as out:
        for count,line in enumerate(islice(original,args.frames),1):
            row = decode_record(line)
            if not app.is_running() or row["sequence"] != count:
                raise RuntimeError(f"stopped or missing source exposure {count}")
            place(translation, rotation, Pose(*row["truth_xy_yaw"]))
            if pan_angles:
                pan_rotation.Set(math.degrees(pan_angles[count-1]))
            rep.orchestrator.step(rt_subframes=MIN_CAPTURE_SUBFRAMES, delta_time=0., wait_for_render=True)
            save_pair(args.output/"stereo", count, *(mono8(color.get_data(), *size) for color,size in eyes))
            out.write(json.dumps({k:row[k] for k in keys if k in row},separators=(",",":"))+"\n")
    if count != args.frames:
        raise ValueError(f"only {count} frames in source")
    manifest = dict(source=args.source.name, source_sha256=hashlib.sha256((args.source/"frames.jsonl").read_bytes()).hexdigest(),
                    floor=args.floor, spacing=args.spacing, frames=count, camera_model=cfg["camera_model"],
                    zero_delay_render=True,min_capture_subframes=MIN_CAPTURE_SUBFRAMES)
    (args.output/"capture.json").write_text(json.dumps(manifest,indent=2)+"\n")


def replay(folder):
    from odometry import StereoVO

    manifest = folder/"capture.json"
    if manifest.is_file():
        expected_count = decode_record(manifest.read_text())["frames"]
    else:
        expected_count = decode_record((folder/"setup.json").read_text())["settings"]["frames"]
    pairs = sum(1 for _ in (folder/"stereo").glob("*.npy"))
    if pairs != expected_count:
        raise ValueError(f"expected {expected_count} stereo pairs, found {pairs}")
    tracker = previous = first_gravity = None
    worst = 0.
    negative = []
    valid = 0
    trajectory = []
    digest = hashlib.sha256()
    with (folder/"frames.jsonl").open() as stream:
        for seq,line in enumerate(stream,1):
            r = decode_record(line)
            if r["sequence"] != seq:
                raise ValueError(f"missing exposure {seq}")
            if tracker is None:
                c = r["camera_calibration"]
                moving_mount = "pan" in r
                eye = c["left"]
                tracker = StereoVO(**{k:eye[k] for k in ("fx","fy","cx","cy")}, baseline_m=c["baseline_m"],
                                   base_from_left=c["base_from_left"],left_from_right=c["left_from_right"],
                                   right_intrinsics=c["right"],inertial=True,imu_calibration=r["imu_calibration"])
            left,right = read_pair(folder/"stereo",seq,width=eye["width"],height=eye["height"])
            digest.update(left)
            digest.update(right)
            if moving_mount != ("pan" in r):
                raise ValueError(f"missing or inconsistent pan estimate at exposure {seq}")
            extrinsics = {"base_from_left":np.asarray(r["pan"]["base_from_left"])} if moving_mount else {}
            result = tracker.update(left,right,r["stereo_timestamp_ns"],r["imu_samples"],**extrinsics)
            truth = r["truth_xy_yaw"]
            if result["gravity_rig_m_per_s2"] is not None and first_gravity is None:
                first_gravity = seq
            if previous is not None and result["valid"]:
                dx,dy = truth[0]-previous[0],truth[1]-previous[1]
                cs,sn = math.cos(previous[2]),math.sin(previous[2])
                truth_delta = (cs*dx+sn*dy,-sn*dx+cs*dy)
                delta = result["delta"]
                residual = math.dist(truth_delta,delta[:2])
                worst = max(worst,residual)
                valid += 1
                if delta[0] < -.05 and truth_delta[0] > 0:
                    negative.append(dict(sequence=seq, reported_forward_m=delta[0], true_forward_m=truth_delta[0],
                                         translation_error_m=residual))
            previous = truth
            trajectory.append(result["delta"] if result["valid"] else None)
    if not trajectory or len(trajectory) != expected_count:
        raise ValueError(f"expected {expected_count} exposures, replayed {len(trajectory)}")
    return dict(frames=len(trajectory), valid_increments=valid, stereo_sha256=digest.hexdigest(), first_gravity_capture=first_gravity,
                maximum_increment_translation_error_m=worst, reverse_jumps=negative, increments=trajectory)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    cmd = parser.add_subparsers(dest="operation",required=True)
    create = cmd.add_parser("render")
    create.add_argument("source",type=Path,help="recorded planar VIO drive with setup.json and frames.jsonl")
    create.add_argument("output",type=Path,help="new capture directory")
    create.add_argument("--spacing",choices=("authored","perturbed"),default="authored")
    create.add_argument("--floor",choices=("authored","plain"),default="authored")
    create.add_argument("--frames",type=int,default=360,help="from startup, including gravity initialization")
    play = cmd.add_parser("replay")
    play.add_argument("folder",type=Path,help="drive or fixed-pose capture with stereo/ and frames.jsonl")
    play.add_argument("report",type=Path)
    play.add_argument("--repeats",type=int,default=1)
    args = parser.parse_args()
    if args.operation == "render":
        if args.frames < 2 or args.output.exists():
            parser.error("choose a new capture directory and at least two frames")
        from render_drive import run_headless
        run_headless(render,args,zero_delay=True)
    else:
        if args.repeats < 1:
            parser.error("--repeats must be positive")
        reports = [replay(args.folder) for _ in range(args.repeats)]
        args.report.write_text(json.dumps(reports,allow_nan=False,indent=2)+"\n")


if __name__ == "__main__":
    main()
