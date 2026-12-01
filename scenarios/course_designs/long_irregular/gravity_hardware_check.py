#!/usr/bin/env python3
"""Check a saved hand-guided D455 gravity transition using the original stereo exposures."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "autonomy"))
from recorded_schema import decode_record

import cv2
import numpy as np
from scipy.spatial.transform import Rotation


ROOT = Path(__file__).resolve().parents[3]
CASE = ROOT / ".local/runs/d455-usb3-20261125T231126Z/guided-motion-6GUFJaRN"
SOURCES = ("packet.json", "ir_left.y8", "ir_right.y8", "tracking-hardware/motion-summary.json",
           "tracking-hardware/vo-poses.jsonl", "tracking-hardware/vio-poses.jsonl")


def digest(path):
    with path.open("rb") as data:
        return hashlib.file_digest(data, "sha256").hexdigest()


def read_rows(path):
    with path.open() as data:
        return [decode_record(line) for line in data]


def relative_step(previous, current):
    if previous["epoch"] != current["epoch"] or current["timestamp_ns"] <= previous["timestamp_ns"]:
        raise ValueError("The pose increment must belong to one continuous estimator epoch")
    rotation = Rotation.from_quat(previous["xyzw"])
    translation = rotation.inv().apply(np.subtract(current["xyz_m"], previous["xyz_m"]))
    turn = rotation.inv() * Rotation.from_quat(current["xyzw"])
    return describe(translation, turn)


def describe(translation, turn):
    return {"translation_in_previous_left_optical_m": translation.tolist(),
            "translation_norm_m": float(np.linalg.norm(translation)),
            "rotation_vector_in_previous_left_optical_rad": turn.as_rotvec().tolist(),
            "rotation_angle_deg": float(np.degrees(turn.magnitude()))}


def read_eyes(path, packet):
    eyes = {}
    records = {}
    for eye in ("ir_left", "ir_right"):
        clip = packet["stereo_clip"][eye]
        shape = (clip["frames"], clip["height"], clip["width"])
        frames = np.memmap(path / clip["file"], dtype="uint8", mode="r", shape=shape)
        records[eye] = {r["frame_number"]: r for r in packet["records"][eye] if "clip_index" in r}
        eyes[eye] = {i: frames[r["clip_index"]] for i, r in records[eye].items()}
    return eyes, records


def stereo_motion(previous, right, current, intrinsic, baseline, suppress_dots, reference_steps):
    if suppress_dots:
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
        previous, right, current = [cv2.morphologyEx(image, cv2.MORPH_OPEN, kernel)
                                    for image in (previous, right, current)]
    corners = cv2.goodFeaturesToTrack(previous, 1200, .005, 6, blockSize=7).reshape(-1, 2)
    # Use rectified disparity to obtain 3D points in the *previous* left optical frame.
    stereo = cv2.StereoSGBM_create(minDisparity=0, numDisparities=96, blockSize=7, P1=8*49,
        P2=32*49, uniquenessRatio=12, speckleWindowSize=75, speckleRange=2)
    u, v = np.rint(corners).astype(int).T
    disparity = stereo.compute(previous, right)[v, u]/16.
    depth = intrinsic[0, 0]*baseline/np.maximum(1., disparity)
    usable = (disparity > 4) & (depth < 6.)
    points = corners[usable]
    depth = depth[usable]
    normalized = (points-intrinsic[:2, 2])/np.diag(intrinsic)[:2]
    points_3d = np.column_stack((normalized*depth[:, None], depth))
    # Round-trip optical flow drops corners with inconsistent temporal associations.
    prior_uv = np.ascontiguousarray(points, dtype=np.float32).reshape(-1, 1, 2)
    lk = {"winSize": (21, 21), "maxLevel": 3}
    next_uv, forward, _ = cv2.calcOpticalFlowPyrLK(previous, current, prior_uv, None, **lk)
    back_uv, backward, _ = cv2.calcOpticalFlowPyrLK(current, previous, next_uv, None, **lk)
    kept = (forward.ravel() > 0) & (backward.ravel() > 0)
    kept &= np.linalg.norm((back_uv-prior_uv).reshape(-1, 2), axis=1) < .35
    xyz, uv = points_3d[kept], next_uv.reshape(-1, 2)[kept]
    cv2.setRNGSeed(12)
    ok, rv, tv, accepted = cv2.solvePnPRansac(xyz, uv, intrinsic, None, iterationsCount=300,
        reprojectionError=1., confidence=.999, flags=cv2.SOLVEPNP_EPNP)
    if not ok or len(accepted) < 6:
        raise ValueError("Too few PnP inliers for this exposure")
    inliers = accepted.ravel()
    rv, tv = cv2.solvePnPRefineLM(xyz[inliers], uv[inliers], intrinsic, None, rv, tv)
    projected = cv2.projectPoints(xyz[inliers], rv, tv, intrinsic, None)[0].reshape(-1, 2)
    residual = np.linalg.norm(projected-uv[inliers], axis=1)
    # PnP returns current_from_previous. Invert to obtain camera motion in previous axes.
    turn = Rotation.from_rotvec(rv.ravel()).inv()
    result = describe(turn.apply(-tv.ravel()), turn)
    result.update(flow_matches=len(xyz), inliers=len(inliers),
                  median_inlier_reprojection_px=float(np.median(residual)))
    # Score recorded poses on exactly the same correspondences as the independent fit.
    result["native_reprojection_px"] = {}
    for mode, step in reference_steps.items():
        current_from_previous = Rotation.from_rotvec(step["rotation_vector_in_previous_left_optical_rad"]).inv()
        offset = -current_from_previous.apply(step["translation_in_previous_left_optical_m"])
        image = cv2.projectPoints(xyz, current_from_previous.as_rotvec(), offset, intrinsic, None)[0]
        distances = np.linalg.norm(image.reshape(-1, 2)-uv, axis=1)
        result["native_reprojection_px"][mode] = {"median_all_flow_matches": float(np.median(distances)),
                                                  "median_pnp_inliers": float(np.median(distances[inliers]))}
    return result


def archive_context():
    captures = []
    for path in sorted((ROOT / ".local/runs").glob("*/*/**/tracking-hardware/vio-poses.jsonl")):
        rows = read_rows(path)
        if not all("frame_number" in r for r in rows):
            continue
        assert any("gravity_rig_m_per_s2" in r for r in rows)
        reported = [r["frame_number"] for r in rows if r.get("gravity_rig_m_per_s2") is not None]
        captures.append({"path": str(path.relative_to(ROOT)), "poses_sha256": digest(path),
            "frames": len(rows), "frames_with_gravity": len(reported),
            "first_gravity_frame_number": reported[0] if reported else None,
            "max_relative_step_m": max(r.get("step_translation_m", 0.) for r in rows)})
    return captures


def check():
    cv2.setNumThreads(1)
    packet = json.loads((CASE / "packet.json").read_text())
    summary = json.loads((CASE / "tracking-hardware/motion-summary.json").read_text())
    eyes, records = read_eyes(CASE, packet)
    backend = {mode: {r["frame_number"]: r for r in read_rows(CASE / f"tracking-hardware/{mode}-poses.jsonl")}
               for mode in ("vo", "vio")}
    first = next(n for n,r in backend["vio"].items() if r.get("gravity_rig_m_per_s2") is not None)
    intr = packet["intrinsics"]["ir_left"]
    K = np.array([[intr["fx"], 0., intr["cx"]], [0., intr["fy"], intr["cy"]], [0., 0., 1.]])
    baseline = -packet["extrinsics"]["ir_left -> ir_right"]["translation"][0]
    if baseline <= 0 or np.any(intr["coeffs"]):
        raise ValueError("This analysis requires a rectified left eye with positive rightward baseline")
    checks = []
    for frame in range(first-3, first+5):
        prev = frame-1
        row = backend["vio"][frame]
        meta = records["ir_left"][frame]["metadata"]
        result = {"frame_number": frame, "relative_to_first_gravity": frame-first,
            "timestamp_ns": row["timestamp_ns"], "dt_ms": (row["timestamp_ns"]-backend["vio"][prev]["timestamp_ns"])*1e-6,
            "imu_samples": row["imu_registered"], "native_warming_up": row["warming_up"],
            "native_gravity_rig_m_per_s2": row["gravity_rig_m_per_s2"], "gyro_rotation_deg": row["gyro_step_deg"],
            "emitter_mode": meta["frame_emitter_mode"], "exposure_us": meta["actual_exposure"]}
        for mode, rows in backend.items():
            result[mode] = relative_step(rows[prev], rows[frame])
        for name, filtered in (("pnp_raw", False), ("pnp_dot_suppressed", True)):
            result[name] = stereo_motion(eyes["ir_left"][prev], eyes["ir_right"][prev],
                                         eyes["ir_left"][frame], K, baseline, filtered,
                                         {mode: result[mode] for mode in backend})
        checks.append(result)
    return {"capture_directory": str(CASE.relative_to(ROOT)), "cuvslam_version": summary["cuvslam_version"],
        "source_sha256": {name: digest(CASE / name) for name in SOURCES},
        "analysis_sha256": digest(Path(__file__)), "opencv_version": cv2.__version__,
        "numpy_version": np.__version__, "first_gravity_frame_number": first, "event_frame_number": first+1,
        "scope": "Existing hand-guided physical D455 recording in the move cue interval. "
                 "The 3D reference is the preceding left infrared optical frame: x right, y down, z forward. "
                 "Native VO and VIO are separate runs on the same saved stereo images, with IMU in VIO. "
                 "Two calibrated image-only PnP fits check the increments against independent computations. "
                 "Both share the exposures, lens calibration and possible image artifacts. "
                 "The infrared projector was active. No external motion truth or vehicle commands were recorded. "
                 "The PnP reprojection residual describes inliers and is not a bound on metric pose error.",
        "calibration": {"left_intrinsics": intr, "baseline_m": baseline},
        "comparisons": checks, "device_clock_physical_replays": archive_context()}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.write_text(json.dumps(check(), indent=2, allow_nan=False)+"\n")
