#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Measure the exposure lag of recorded planar stereo drives using matched image corners."""
import argparse
import json
import math
from pathlib import Path

from recorded_schema import decode_record

import cv2
import numpy as np

from stereo_recording import read_pair


def camera_matrix(cal):
    return np.array([[cal["fx"],0.,cal["cx"]],[0.,cal["fy"],cal["cy"]],[0.,0.,1.]])


def world_from_eye(row, calibration):
    x,y,yaw = row["truth_xy_yaw"]
    c,s = math.cos(yaw),math.sin(yaw)
    world_from_base = np.array([[c,-s,0.,x],[s,c,0.,y],[0.,0.,1.,0.],[0.,0.,0.,1.]])
    return world_from_base @ row.get("pan",calibration)["base_from_left"]


def correspondence(previous, current):
    """Previous stereo features with a verified match into the current left image."""
    left,right = previous
    corners = cv2.goodFeaturesToTrack(left,450,.008,7)
    if corners is None:
        return None
    settings = dict(winSize=(21,21),maxLevel=3,
                    criteria=(cv2.TERM_CRITERIA_EPS|cv2.TERM_CRITERIA_COUNT,24,.01))

    def track(other):
        xy,ok,_ = cv2.calcOpticalFlowPyrLK(left,other,corners,None,**settings)
        back,reverse_ok,_ = cv2.calcOpticalFlowPyrLK(other,left,xy,None,**settings)
        agrees = np.linalg.norm((back-corners)[:,0,:],axis=1)<.65
        return xy[:,0,:], (ok.ravel()>0)&(reverse_ok.ravel()>0)&agrees

    stereo,stereo_ok = track(right)
    temporal,time_ok = track(current)
    original = corners[:,0,:]
    disparity = original[:,0]-stereo[:,0]
    selected = stereo_ok & time_ok & (abs(original[:,1]-stereo[:,1])<1.) & (disparity>1.)
    if np.count_nonzero(selected)<20:
        return None
    return original[selected],stereo[selected],temporal[selected]


def project(transform, points, intrinsics):
    homogeneous = intrinsics @ (transform @ points)[:3]
    return (homogeneous[:2]/homogeneous[2]).T


def audit(folder):
    cv2.setNumThreads(1)
    setup = folder/"setup.json"
    if setup.exists() and decode_record(setup.read_text())["settings"].get("handling_event"):
        raise ValueError("pixel audit uses planar chassis ground truth")
    rows = [decode_record(line) for line in (folder/"frames.jsonl").read_text().splitlines()]
    if len(rows)<4 or any(r["sequence"]!=i for i,r in enumerate(rows,1)):
        raise ValueError("need four or more consecutive stereo captures")
    cal = rows[0]["camera_calibration"]
    eye = cal["left"]
    intrinsics = camera_matrix(eye)
    proj_left = intrinsics @ np.eye(4)[:3]
    proj_right = camera_matrix(cal["right"]) @ np.linalg.inv(cal["left_from_right"])[:3]
    world_poses = [world_from_eye(row,cal) for row in rows]
    def pair(sequence):
        return read_pair(folder/"stereo",sequence,width=eye["width"],height=eye["height"])
    previous = pair(1)
    records = []
    for i in range(1,len(rows)):
        current = pair(i+1)
        tracks = correspondence(previous,current[0]) if i>=3 else None
        previous = current
        if tracks is None:
            continue
        left,right,observed = tracks
        points = cv2.triangulatePoints(proj_left,proj_right,left.T,right.T)
        points /= points[3]
        predictions = []
        errors = []
        for lag in range(3):
            transform = np.linalg.solve(world_poses[i-lag],world_poses[i-lag-1])
            predicted = project(transform,points,intrinsics)
            predictions.append(predicted)
            errors.append(float(np.median(np.linalg.norm(observed-predicted,axis=1))))
        separation = np.linalg.norm(predictions[0]-predictions[1],axis=1)
        records.append(dict(sequence=i+1,matched_corners=len(left),median_error_px_by_lag=errors,
                            zero_vs_one_pose_prediction_separation_px=float(np.median(separation))))
    def summarize(samples):
        errors = [r["median_error_px_by_lag"] for r in samples]
        return dict(comparisons=len(samples),median_frame_error_px_by_lag=(
            np.median(errors,axis=0).tolist() if samples else None),
            zero_lag_beats_one=sum(e[0]<e[1] for e in errors),
            one_lag_beats_zero=sum(e[1]<e[0] for e in errors))
    return dict(run=folder.name,frames=len(rows),all=summarize(records),
                distinguishable=summarize([r for r in records if r["zero_vs_one_pose_prediction_separation_px"]>1.]),
                lags_in_captures=[0,1,2],frames_scored=records)


if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder",type=Path,help="planar calibrated drive with --record-stereo")
    parser.add_argument("report",type=Path)
    args = parser.parse_args()
    args.report.write_text(json.dumps(audit(args.folder),indent=2,allow_nan=False)+"\n")
