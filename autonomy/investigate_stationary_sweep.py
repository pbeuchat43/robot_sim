#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Trace a stationary D455 sweep from native camera pose to chassis motion.

Use capture once per backend in its normal runtime, then analyze in a runtime with
OpenUSD and scipy. Raw poses are retained only in the local backend reports. The
portable analysis includes exposure IDs, input fingerprints, and selected deltas.
"""
import argparse
import json
import math
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

from recorded_schema import decode_record

import numpy as np
from scipy.spatial.transform import Rotation

import compare_odometry_replay as replay
from camera_setup import FRAMES, STEREO_BODY
from odometry import StereoVO, pose_matrix
from ros_odometry import motion_history


def vector(values):
    return SimpleNamespace(**dict(zip("xyzw", values)))


def rotation_error_deg(a, b):
    return math.degrees(Rotation.from_matrix(a[:3, :3].T @ b[:3, :3]).magnitude())


def pose_record(stamp, matrix):
    rotation = Rotation.from_matrix(matrix[:3, :3]).as_quat().tolist()
    pose = SimpleNamespace(translation=matrix[:3, 3].tolist(), rotation=rotation)
    return SimpleNamespace(timestamp_ns=stamp, world_from_rig=SimpleNamespace(pose=pose))


def ros_truth(history, row, world_from_optical, mount):
    # FLU camera-body columns in world, independently constructed from optical axes.
    body = world_from_optical.copy()
    right, down, forward = world_from_optical[:3, :3].T
    body[:3, :3] = np.column_stack((forward, -right, -down))
    seq, stamp = row["sequence"], row["stereo_timestamp_ns"]
    source = SimpleNamespace(
        source_id="usd", generation=row["generation"], sequence=seq, stream_id="stereo_left",
        clock_domain="exposure", exposure_midpoint_ns=stamp, acquisition_ns=stamp,
    )
    capture = SimpleNamespace(left=source, calibration_id="recorded", header=SimpleNamespace(stamp=stamp))
    pose = SimpleNamespace(
        position=vector(body[:3, 3]), orientation=vector(Rotation.from_matrix(body[:3, :3]).as_quat()),
    )
    odom = SimpleNamespace(
        header=SimpleNamespace(stamp=stamp, frame_id="odom"), child_frame_id=STEREO_BODY,
        pose=SimpleNamespace(pose=pose),
    )
    estimate = SimpleNamespace(
        schema_version=2, configuration_id="oracle", capture=capture, odometry=odom, mode="vio",
        estimator_generation="oracle", association_epoch=1, sequence=seq, published_ns=stamp,
        tracking_start_stamp_ns=1, gravity_state=1, first_gravity_stamp_ns=0,
        first_gravity_capture_known=False, visual_support_known=False, covariance_known=False,
    )
    return history.update(capture, estimate, mount, stamp)


def original_stage(folder):
    from pxr import Sdf, Usd

    drive = (folder / "drive.usda").resolve()
    layer = Sdf.Layer.FindOrOpen(str(drive))
    source = decode_record((folder / "setup.json").read_text())["source_sha256"]
    assets = {name: sha for name, sha in source.items() if Path(name).suffix in (".usda", ".usdc")}
    references = layer.GetPrimAtPath("/World").referenceList.explicitItems
    if len(references) != 1:
        raise ValueError("expected one original world reference in the recorded drive")
    course = Path(references[0].assetPath)
    world_key, = [name for name in assets if course.as_posix().endswith(name)]
    original = (drive.parent / course).resolve()
    if original.is_file():
        stage = Usd.Stage.Open(layer)
    else:
        # Runs can outlive the detached capture checkout. Replace its course path
        # in memory only. Require all composed scene assets to match the manifest.
        checkout = Path(__file__).resolve().parents[1]
        clone = Sdf.Layer.CreateAnonymous()
        clone.TransferContent(layer)
        clone.GetPrimAtPath("/World").referenceList.explicitItems = [Sdf.Reference(str(checkout / world_key))]
        stage = Usd.Stage.Open(clone)
    used = [Path(item.realPath) for item in stage.GetUsedLayers() if item.realPath]
    for name, sha in assets.items():
        paths = [path for path in used if path.as_posix().endswith("/" + name)]
        if len(paths) != 1 or replay.file_digest(paths[0]) != sha:
            raise ValueError(f"original composed asset is missing or changed: {name}")
    return stage, assets


def usd_truth(folder, rows):
    from pxr import Usd, UsdGeom

    stage, assets = original_stage(folder)
    root = "/World/Robot"
    mast = root+"/front_camera_mount"
    rig = stage.GetPrimAtPath(mast)
    if not rig or rig.GetVariantSet("cameraModel").GetVariantSelection() != "d455":
        raise ValueError("drive.usda must resolve its original vehicle and D455 variant")
    selection = [stage.GetPrimAtPath(mast+"/"+FRAMES[side]+"/Camera") for side in ("left","right","rgb")]
    if not all(prim.IsA(UsdGeom.Camera) for prim in selection):
        raise ValueError("original renderer camera prim missing (check referenced course asset)")
    pan = [decode_record(s) for s in (folder/"pan-truth.jsonl").open()] if (folder/"pan-truth.jsonl").exists() else None
    if pan is not None and len(pan) != len(rows):
        raise ValueError("pan truth capture count mismatch")
    usd_to_optical = np.diag([1.,-1.,-1.,1.])
    results, positions, rotations, angles, baselines, rgb_origin, rgb_axes = [], [], [], [], [], [], []
    for index, row in enumerate(rows):
        n = index + 1
        frame = (row["stereo_timestamp_ns"] - rows[0]["stereo_timestamp_ns"]) * stage.GetTimeCodesPerSecond() / 1e9
        if row["sequence"] != n or abs(frame - index) > 1e-6:
            raise ValueError("USD frame does not correspond to the original sensor exposure")
        t = Usd.TimeCode(index)
        cache = UsdGeom.XformCache(t)
        base = np.asarray(cache.GetLocalToWorldTransform(stage.GetPrimAtPath(root))).T
        left,right,rgb = [np.asarray(cache.GetLocalToWorldTransform(p)).T @ usd_to_optical for p in selection]
        camera = rows[0]["camera_calibration"]
        logged = row.get("pan",{}).get("base_from_left",camera["base_from_left"])
        world_from_logged = base @ logged
        positions.append(np.linalg.norm(world_from_logged[:3,3]-left[:3,3]))
        rotations.append(rotation_error_deg(world_from_logged,left))
        baselines.append(np.max(np.abs(np.linalg.solve(left,right)-camera["left_from_right"])))
        rgb_est = base @ row.get("pan",{}).get("base_from_rgb",camera["base_from_rgb"])
        rgb_origin.append(np.linalg.norm(rgb_est[:3,3]-rgb[:3,3]))
        rgb_axes.append(rotation_error_deg(rgb_est,rgb))
        if pan is not None:
            measured = pan[index]
            if measured["sequence"] != n or measured["stereo_timestamp_ns"] != row["stereo_timestamp_ns"]:
                raise ValueError("pan truth identity differs from the exposure")
            authored_deg = rig.GetAttribute("xformOp:rotateZ:pan").Get(t)
            angles.append(abs(authored_deg-math.degrees(measured["pan_angle_rad"])))
        results.append(left)
    cal = rows[0]["camera_calibration"]
    first = UsdGeom.XformCache(Usd.TimeCode(0))
    first_rgb = np.asarray(first.GetLocalToWorldTransform(selection[2])).T @ usd_to_optical
    mid = np.asarray(rig.GetAttribute("xformOp:translate").Get())
    pivot_rel = np.asarray(rig.GetAttribute("xformOp:translate:panPivot").Get())
    steps = [np.linalg.solve(prior, current) for prior, current in zip(results, results[1:])]
    return results, dict(captures=len(rows), world_from_left_camera_prim=selection[0].GetPath().pathString,
                         drive_sha256=replay.file_digest(folder / "drive.usda"), verified_scene_assets_sha256=assets,
                         max_true_optical_translation_step_m=max(np.linalg.norm(step[:3,3]) for step in steps),
                         max_true_camera_rotation_step_deg=max(rotation_error_deg(np.eye(4), step) for step in steps),
                         pivot_in_chassis_m=(mid+pivot_rel).tolist(),
                         renderer_pan_truth_captures=len(angles),
                         max_pan_vs_renderer_truth_deg=max(angles,default=None),
                         max_left_origin_vs_issued_command_mount_m=max(positions),
                         max_left_rotation_vs_issued_command_mount_deg=max(rotations),
                         max_right_vs_left_calibration_matrix_abs=max(baselines),
                         max_rgb_origin_vs_issued_command_mount_m=max(rgb_origin),
                         max_rgb_rotation_vs_issued_command_mount_deg=max(rgb_axes),
                         first_rgb_origin_vs_original_live_usd_m=float(np.linalg.norm(first_rgb[:3,3]-cal["usd_rgb_origin_world_m"])),
                         first_rgb_axes_vs_original_live_usd_abs=float(np.max(np.abs(first_rgb[:3,:3].T-cal["usd_rgb_axes_world"]))))


def construct_tracker(impl, stream):
    camera = stream.camera
    intrinsics = {key: camera["left"][key] for key in ("fx", "fy", "cx", "cy")}
    return impl(
        **intrinsics, baseline_m=camera["baseline_m"], left_from_right=camera["left_from_right"],
        base_from_left=camera["base_from_left"], right_intrinsics=camera["right"],
        inertial=True, imu_calibration=stream.imu,
    )


def oracle(stream, truth):
    # Substitute only the output of Track. Real pose conversion, input handling,
    # association, previous-frame memory, and the logged motion of the mast run normally.
    api = Mock()
    api.get_version.return_value = ("usd-oracle", 0, 0, 0)
    api.ImuMeasurement.side_effect = lambda **values: SimpleNamespace(**values)
    native = api.Tracker.return_value
    native.get_last_observations.return_value = [0] * 20
    native.get_last_gravity.return_value = None
    native.odom.get_state.return_value = SimpleNamespace(warming_up=False)
    with patch.dict("sys.modules", {"cuvslam": api}):
        tracker = construct_tracker(StereoVO, stream)
    native.track.side_effect = [(pose_record(row["stereo_timestamp_ns"], pose), None) for row, pose in truth]
    ros = motion_history("vio", "oracle")
    residuals = {"desktop": [], "ros": []}
    for (row, base, left, right), (_, pose) in zip(stream.exposures(), truth, strict=True):
        desktop = tracker.update(
            left, right, row["stereo_timestamp_ns"], row["imu_samples"], base_from_left=base,
            capture_sequence=row["sequence"], camera_generation=row["generation"], clock_domain="oracle",
        )
        for tag, result in (("desktop", desktop), ("ros", ros_truth(ros, row, pose, base))):
            if result["valid"]:
                residuals[tag].append(result["delta"])
    if any(len(values)!=len(truth)-1 for values in residuals.values()):
        raise ValueError("an exact pose failed to anchor or produce a consecutive delta")
    return {tag:dict(valid_increments=len(values),
                     max_false_planar_chassis_step_m=max(math.hypot(*r[:2]) for r in values),
                     max_false_chassis_yaw_deg=max(abs(math.degrees(r[2])) for r in values))
            for tag,values in residuals.items()}


class NativeProbe:
    """Observe the unmodified Python native call and its exported stereo landmark IDs."""
    def __init__(self, tracker):
        self.native = tracker
        self.last_pose = None

    def __getattr__(self,key):
        return getattr(self.native,key)

    def track(self,stamp,images):
        estimate, ancillary = self.native.track(stamp,images)
        pose = estimate.world_from_rig
        self.last_pose = pose_matrix(pose.pose).tolist() if pose is not None else None
        return estimate, ancillary


class DesktopProbe(StereoVO):
    def _start(self,height,width):
        super()._start(height,width)
        self.tracker=NativeProbe(self.tracker)

    def update(self,*args,**kwargs):
        out=super().update(*args,**kwargs)
        out["raw_world_from_camera"] = self.tracker.last_pose if self.tracker is not None else None
        if self.tracker is not None:
            left,right=[{obs.id:(obs.u,obs.v) for obs in self.tracker.get_last_observations(i)} for i in (0,1)]
            ids=left.keys() & right.keys()
            disparity=np.asarray([left[i][0]-right[i][0] for i in ids])
            vertical=np.asarray([abs(left[i][1]-right[i][1]) for i in ids])
            out["matches"]=dict(left=len(left),right=len(right),common_stereo_ids=len(ids),
                positive_disparity_gt_one_px=int(np.sum(disparity>1)),
                median_disparity_px=float(np.median(disparity)) if len(ids) else None,
                median_vertical_mismatch_px=float(np.median(vertical)) if len(ids) else None)
        return out


def capture_backend(args):
    original_score = replay.score_row

    def retain_pose(row, result):
        entry=original_score(row,result)
        if args.backend=="desktop":
            entry["world_from_sensor"]=result.get("raw_world_from_camera")
            entry["exported_features"]=result.get("matches")
        else:
            entry["world_from_sensor"]=result.get("odom_from_body")
        return entry

    rec=replay.Recording(args.folder)
    with patch.object(replay,"score_row",retain_pose):
        if args.backend=="desktop":
            import odometry
            with patch.object(odometry,"StereoVO",DesktopProbe):
                rows,identity=replay.desktop(rec,"vio")
        else:
            rows,identity=replay.run_ros(rec,args.prefix,args.output,"vio")
    replay.statistics(rows)
    return dict(backend=args.backend,identity=identity,captures=rows,input_sha256=rec.digest.hexdigest())


def first_crossings(rows):
    events={}
    for threshold in (.01,.10,1.):
        for row in rows:
            if row["valid"] and math.hypot(*row["delta"][:2]) >= threshold:
                events[str(threshold)]=row["sequence"]
                break
    return events


def relative_poses(report,poses,rows,selected):
    measurements=report["captures"]
    # The C++ wrapper emits a FLU body pose at the optical centre. Relative translations
    # in body coordinates become left-optical translations by this fixed basis change.
    optical_from_flu=np.eye(4)
    optical_from_flu[:3,:3]=[[0.,-1.,0.],[0.,0.,-1.],[1.,0.,0.]]
    quantified=[]
    for n in selected:
        if n<2: continue
        before,after=measurements[n-2:n]
        expected=np.linalg.solve(poses[n-2],poses[n-1])
        diag=dict(sequence=n,exposure_ns=rows[n-1]["stereo_timestamp_ns"],
                  pan_prior_deg=math.degrees(rows[n-2].get("pan",{}).get("estimated_angle_rad",0.)),
                  pan_deg=math.degrees(rows[n-1].get("pan",{}).get("estimated_angle_rad",0.)),
                  true_previous_optical_from_current_xyz_m=expected[:3,3].tolist(),
                  true_optical_rotation_vector_deg=Rotation.from_matrix(expected[:3,:3]).as_rotvec(degrees=True).tolist(),
                  true_camera_rotation_deg=rotation_error_deg(np.eye(4),expected),
                  chassis_delta=after["delta"],reason=after["reason"])
        if after.get("exported_features"):
            diag["exported_features"]=after["exported_features"]
        if after["valid"] and before.get("world_from_sensor") is not None and after.get("world_from_sensor") is not None:
            actual=np.linalg.solve(before["world_from_sensor"],after["world_from_sensor"])
            if report["backend"]=="ros":
                actual=optical_from_flu @ actual @ np.linalg.inv(optical_from_flu)
            diag.update(estimated_previous_optical_from_current_xyz_m=actual[:3,3].tolist(),
                        estimated_optical_rotation_vector_deg=Rotation.from_matrix(actual[:3,:3]).as_rotvec(degrees=True).tolist(),
                        camera_translation_error_m=float(np.linalg.norm(actual[:3,3]-expected[:3,3])),
                        estimated_camera_rotation_deg=rotation_error_deg(np.eye(4),actual),
                        camera_rotation_error_deg=rotation_error_deg(expected,actual))
        quantified.append(diag)
    return quantified


def summarize_run(folder, pairs, probes):
    rows=[decode_record(line) for line in (folder/"frames.jsonl").open()]
    poses,geometry=usd_truth(folder,rows)
    reference=np.asarray(rows[0]["truth_xy_yaw"])
    if any(not np.allclose(row["truth_xy_yaw"],reference,rtol=0.,atol=1e-12) for row in rows):
        raise ValueError("this stationary diagnostic requires a fixed scoring pose")
    rec=replay.Recording(folder)
    transforms=oracle(rec,list(zip(rows,poses,strict=True)))
    evidence=dict(run=folder.name,source_sha256=rec.digest.hexdigest(),geometry=geometry,
                  exact_poses_through_chassis_transforms=transforms, measured={})
    for mode,file in pairs.items():
        report=decode_record(file.read_bytes())
        if report["input_sha256"] != rec.digest.hexdigest():
            raise ValueError(f"input hash mismatch in {file}")
        measured=report["captures"]
        steps=[math.hypot(*r["delta"][:2]) for r in measured if r["valid"]]
        still=[math.hypot(*r["delta"][:2]) for i,r in enumerate(measured) if i>0 and r["valid"]
               and rotation_error_deg(poses[i-1],poses[i])<1e-5]
        evidence["measured"][mode]=dict(report=file.name,report_sha256=replay.file_digest(file),
            valid_increments=len(steps),first_false_planar_chassis_step_at_least_m=first_crossings(measured),
            max_false_planar_chassis_step_m=max(steps,default=None),unchanged_camera_steps=len(still),
            max_false_step_at_unchanged_camera_pose_m=max(still,default=None))
    if probes:
        for backend,file in probes.items():
            report = decode_record(file.read_bytes())
            measured = report["captures"]
            replay.statistics(measured)
            if report["input_sha256"] != rec.digest.hexdigest():
                raise ValueError(f"probe input hash mismatch in {file}")
            crossings=first_crossings(measured)
            worst=max((math.hypot(*r["delta"][:2]),r["sequence"]) for r in measured if r["valid"])[1]
            previous = evidence["measured"][backend]["first_false_planar_chassis_step_at_least_m"]
            ids=sorted(set([2,3,16,17,worst,*crossings.values(),*previous.values()]))
            identity = report["identity"]
            if backend == "ros":
                version = identity["build_manifest"]["upstream"]
            else:
                version = dict(cuvslam=identity["version"], binary_sha256=identity["binary_sha256"])
            evidence["measured"][backend]["new_probe"]=dict(report=file.name,report_sha256=replay.file_digest(file),
                first_false_planar_chassis_step_at_least_m=crossings,raw_pose_frame="left_optical" if backend=="desktop" else STEREO_BODY,
                version=version, samples=relative_poses(report,poses,rows,ids))
    return evidence


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    sub=parser.add_subparsers(dest="action",required=True)
    probe=sub.add_parser("capture")
    probe.add_argument("backend",choices=("desktop","ros"))
    probe.add_argument("folder",type=Path)
    probe.add_argument("output",type=Path)
    probe.add_argument("--prefix",type=Path)
    report=sub.add_parser("analyze")
    report.add_argument("sweep",type=Path)
    report.add_argument("locked",type=Path)
    report.add_argument("original_results",type=Path)
    report.add_argument("diagnostics",type=Path)
    report.add_argument("output",type=Path)
    report.add_argument("--probes",action="store_true",help="include the original sweep's new per-backend 6-DoF probes")
    args=parser.parse_args()
    if args.action=="capture":
        out=capture_backend(args)
    else:
        orig={key:args.original_results/(key+"-stationary.json") for key in ("desktop","ros","vo-desktop","vo-ros")}
        locked={key:args.diagnostics/(key+"-locked.json") for key in ("desktop","ros")}
        probes={key:args.diagnostics/(key+"-sweep-poses.json") for key in ("desktop","ros")} if args.probes else {}
        out=dict(
            method={
                "pose_truth": "OpenUSD XformCache samples each left/right/RGB Camera leaf in drive.usda at its original exposure. World poses combine the chassis history, shaft pivot, renderer pan time samples and the CAD camera hierarchy. Camera right/up/back is converted to optical right/down/forward.",
                "cross_checks": "The sweep's timestamped renderer pan-truth and the first original live USD RGB origin/axes check the authored scene. Issued-command mount transforms are checked against this independent USD path at every exposure.",
                "oracle": "The desktop Track pose and ROS odometry message carry these world poses through the existing StereoVO.update and ROS motion-history update with the recorded camera mount on each end. These rows test conversion only. Native-GPU results come from separate image/IMU replays.",
                "units": "Delta contains chassis forward metres, left metres and yaw radians. Optical translations are current origins relative to previous origins, expressed in the previous left optical frame. Rotation errors are SO(3) geodesic angles in degrees.",
                "native_features": "Desktop SDK 17.0.1 labels Observation.id as the unique observed landmark ID. Counts and disparities summarize exported observations by eye and their ID intersection. Solver inlier membership and triangulation decisions are unavailable. ROS exposes no per-eye support on this configuration.",
                "repeats": "Original and new native probe results are independently measured estimator runs. Each includes the first capture crossing each listed threshold. Missing thresholds were never reached on that run."
            },
            sweep=summarize_run(args.sweep,orig,probes),
            matched_locked=summarize_run(args.locked,locked,{})
        )
    args.output.write_text(json.dumps(out,allow_nan=False,indent=2)+"\n")


if __name__=="__main__":
    main()
