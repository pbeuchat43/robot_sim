# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Observe cuVSLAM's public C++ pose, frame delta and IMU state on saved stereo/IMU inputs."""
import argparse
import hashlib
import json
import time
from itertools import islice
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(ROOT / "autonomy"))
from recorded_schema import recorded_tree
from odometry import imu_extrinsic_quaternion, pose_matrix
from gravity_probe import Probe


def matrix(data):
    return pose_matrix(SimpleNamespace(rotation=data[0], translation=data[1]))


def transform2d(truth):
    x, y, yaw = truth
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s, x], [s, c, y], [0., 0., 1.]])


def landmark_correction(old, new, base):
    """Fit common world-coordinate map points with a rigid transform; downweight map reshaping."""
    ids = sorted(old.keys() & new.keys())
    if len(ids) < 8:
        return None
    a = np.array([old[i] for i in ids])
    b = np.array([new[i] for i in ids])
    mask = np.ones(len(ids), dtype=bool)
    for _ in range(4):
        aa, bb = a[mask], b[mask]
        u, _, vt = np.linalg.svd((aa-aa.mean(axis=0)).T @ (bb-bb.mean(axis=0)))
        rot = vt.T @ np.diag([1., 1., np.linalg.det(vt.T @ u.T)]) @ u.T
        shift = bb.mean(axis=0) - rot @ aa.mean(axis=0)
        err = np.linalg.norm(a @ rot.T + shift - b, axis=1)
        # Keep at least the closest 70%, with a 5 mm floor for nearly rigid updates.
        mask = err <= max(.005, np.quantile(err, .70))
    transform = np.eye(4)
    transform[:3, :3], transform[:3, 3] = rot, shift
    relative = np.linalg.solve(base, transform @ base)
    return dict(common_ids=len(ids), median_residual_m=float(np.median(err)),
                p90_residual_m=float(np.quantile(err,.90)),
                correction_at_vehicle_xyz_m=relative[:3, 3].tolist(),
                correction_yaw_rad=float(np.arctan2(relative[1,0], relative[0,0])))


def run(folder, mode, pace, frames, landmarks):
    digest = hashlib.sha256()
    previous = None
    previous_truth = None
    previous_imu_pose = None
    first_gravity = None
    live_gravity = None
    schedule = []
    rows = []
    old_points = {}
    tracker = None
    with (folder / "frames.jsonl").open() as log:
        for seq, line in enumerate(islice(log, frames), 1):
            original = json.loads(line)
            r = recorded_tree(original)
            assert r["sequence"] == seq
            if tracker is None:
                source_cal, source_imu = original["camera_calibration"], original["imu_calibration"]
                cal, imu = r["camera_calibration"], r["imu_calibration"]
                moving_mount = "pan" in r
                rig_from_imu = np.array(imu["left_from_imu"])
                arguments = [cal, imu, imu_extrinsic_quaternion(rig_from_imu), mode == "fused"]
                tracker = Probe(*arguments, True) if landmarks else Probe(*arguments)
            pair = np.load(folder / "stereo" / f"{seq:06d}.npy", allow_pickle=False)
            digest.update(pair.tobytes())
            stamp = r["stereo_timestamp_ns"]
            digest.update(json.dumps([stamp, original["imu_samples"], source_cal, source_imu], sort_keys=True,
                                     separators=(",", ":")).encode())
            if moving_mount != ("pan" in r):
                raise ValueError(f"missing or inconsistent pan estimate at exposure {seq}")
            if moving_mount:
                digest.update(json.dumps(r["pan"]["base_from_left"],separators=(",",":")).encode())
            base_from_rig = np.array(r["pan"]["base_from_left"] if moving_mount else cal["base_from_left"])
            # Anchor after the slow first call, just as the drive waits for that call.
            if seq == 2:
                offset_ns = time.monotonic_ns() - r["timing"]["odometry_start_ns"]
            if pace == "recorded" and seq >= 2:
                remaining = offset_ns + r["timing"]["odometry_start_ns"] - time.monotonic_ns()
                if remaining > 0:
                    time.sleep(remaining * 1e-9)
            schedule.append(time.monotonic_ns())
            state = tracker.step(stamp, pair, r["imu_samples"])
            truth = transform2d(r["truth_xy_yaw"])
            sample = dict(sequence=seq, valid=bool(state))
            if r["vo"]["gravity_rig_m_per_s2"] is not None and live_gravity is None:
                live_gravity = seq
            if state:
                if state["gravity"] is not None and first_gravity is None:
                    first_gravity = seq
                world_rig = matrix(state["pose"])
                world_base = world_rig @ np.linalg.inv(base_from_rig)
                world_imu = world_rig @ rig_from_imu
                local_points = state.pop("landmarks", {})
                if landmarks:
                    points = {i:world_rig[:3,:3] @ x + world_rig[:3,3] for i,x in local_points.items()}
                    sample["map_fit"] = landmark_correction(old_points, points, world_base)
                    old_points = points
                sample.update(native=state)
                if previous is not None:
                    dt = (stamp - old_stamp) * 1e-9
                    rel = np.linalg.solve(previous, world_base)
                    delta = previous_base_from_rig @ matrix(state["delta"]) @ np.linalg.inv(base_from_rig)
                    reference = np.linalg.solve(previous_truth, truth)
                    sample.update(reported_base_delta_xyz_m=rel[:3, 3].tolist(),
                                  truth_base_delta_xy_m=reference[:2, 2].tolist(),
                                  native_delta_difference_m=float(np.linalg.norm(delta[:3, 3] - rel[:3, 3])),
                                  native_rotation_difference=float(np.max(np.abs(delta[:3,:3] - rel[:3,:3]))),
                                  planar_error_m=float(np.linalg.norm(rel[:2, 3] - reference[:2, 2])))
                    if "velocity" in state:
                        measured = np.array(state["velocity"])
                        finite_difference = (world_imu[:3, 3] - previous_imu_pose[:3, 3]) / dt
                        visual_formula = (previous_imu_pose @ np.linalg.inv(world_imu))[:3, 3] / dt
                        project = world_base[:3, :3].T
                        sample.update(imu_velocity_in_current_base_m_per_s=(project @ measured).tolist(),
                                      imu_velocity_from_pose_m_per_s=(project @ finite_difference).tolist(),
                                      velocity_error_visual_formula_m_per_s=float(np.linalg.norm(measured - visual_formula)),
                                      velocity_error_forward_difference_m_per_s=float(np.linalg.norm(measured - finite_difference)))
                previous, previous_imu_pose = world_base, world_imu
            else:
                previous = previous_imu_pose = None
                old_points = {}
            rows.append(sample)
            previous_truth, old_stamp, previous_base_from_rig = truth, stamp, base_from_rig
    if len(rows) != frames or live_gravity is None:
        raise RuntimeError("Incomplete input prefix or no recorded transition")
    pairs = [s for s in rows if "reported_base_delta_xyz_m" in s]
    jumps = [s["sequence"] for s in pairs if s["reported_base_delta_xyz_m"][0] < -.05
             and s["truth_base_delta_xy_m"][0] > 0]
    center = first_gravity or live_gravity
    window = [s for s in rows if abs(s["sequence"]-center) <= 4 or s["sequence"] in jumps]
    visual = [s for s in pairs if first_gravity and 10 <= s["sequence"] < first_gravity]
    def median(seq):
        return float(np.median(seq)) if seq else None
    summary = dict(source=folder.name, mode=mode, pace=pace, landmarks=landmarks, frames=frames, inputs_sha256=digest.hexdigest(),
                   valid_pairs=len(pairs), recorded_first_gravity=live_gravity, first_gravity=first_gravity,
                   reverse_events=jumps, median_host_interval_ms=median((np.diff(schedule)*1e-6).tolist()),
                   max_delta_difference_m=max(s["native_delta_difference_m"] for s in pairs),
                   max_delta_rotation_element_difference=max(s["native_rotation_difference"] for s in pairs),
                   pre_gravity_median_velocity_error_visual_formula_m_per_s=median(
                       [s["velocity_error_visual_formula_m_per_s"] for s in visual]),
                   pre_gravity_median_velocity_error_forward_difference_m_per_s=median(
                       [s["velocity_error_forward_difference_m_per_s"] for s in visual]),
                   peak_raw_planar_error_m=max(s["planar_error_m"] for s in pairs),
                   diagnostic_window=window)
    if mode == "stereo":
        summary["comparison_xy_by_sequence"] = {s["sequence"]:s["reported_base_delta_xyz_m"][:2] for s in pairs}
    return summary


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--frames", type=int, default=480)
    parser.add_argument("--pace", choices=("recorded", "fast"), default="fast")
    parser.add_argument("--mode", choices=("fused", "stereo"), default="fused")
    parser.add_argument("--landmarks", action="store_true")
    args = parser.parse_args()
    result = run(args.folder, args.mode, args.pace, args.frames, args.landmarks)
    args.output.write_text(json.dumps(result, indent=2, allow_nan=False)+"\n")
    print(result["source"], result["mode"], result["pace"], result["first_gravity"], result["reverse_events"])
