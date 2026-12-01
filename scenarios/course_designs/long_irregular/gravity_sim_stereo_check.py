#!/usr/bin/env python3
"""Estimate motion around native gravity initialization from the saved simulated D455 stereo pair."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from gravity_hardware_check import describe, digest, stereo_motion

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2]/'autonomy'))
from recorded_schema import decode_record
from stereo_recording import read_pair


def planar(x, y, yaw):
    t = np.eye(4)
    t[:3,:3] = Rotation.from_rotvec([0.,0.,yaw]).as_matrix()
    t[:2,3] = [x,y]
    return t


def project(t):
    return [float(t[0,3]), float(t[1,3]), math.atan2(t[1,0],t[0,0])]


def check(run):
    # Stop reading after g+4, so a saved diagnostic also works while the drive continues.
    rows = {}
    g = None
    with (run/'frames.jsonl').open('rb') as stream:
        for line in stream:
            r=decode_record(line)
            seq=r['sequence']
            if seq==1:
                cal=r['camera_calibration']
            if g is None and r['vo']['gravity_rig_m_per_s2'] is not None:
                g=seq
            rows[seq]=(r,hashlib.sha256(line).hexdigest())
            if g is not None and seq>=g+4:
                break
    if g is None or g+4 not in rows or g<5:
        raise ValueError(f'{run.name} lacks a complete first gravity window')
    left=cal['left']
    k=np.asarray([[left['fx'],0.,left['cx']],[0.,left['fy'],left['cy']],[0.,0.,1.]])
    base_left=np.asarray(cal['base_from_left'])
    left_base=np.linalg.inv(base_left)
    assert np.allclose(left_base@base_left,np.eye(4))
    # Drop the same hood region as native tracking. Retaining the top-left origin
    # lets the crop use the full sensor's intrinsic matrix without an offset.
    bottom=round(left['height']*140/480)
    views={}
    frames={}
    for seq in range(g-4,g+5):
        views[seq]=[eye[:left['height']-bottom] for eye in
                    read_pair(run/'stereo',seq,width=left['width'],height=left['height'])]
        frames[seq]=dict(stereo_sha256=digest(run/'stereo'/f'{seq:06d}.npy'),row_sha256=rows[seq][1])
    output=[]
    for seq in range(g-3,g+5):
        prev=rows[seq-1][0]
        curr=rows[seq][0]
        truth=np.linalg.solve(planar(*prev['truth_xy_yaw']),planar(*curr['truth_xy_yaw']))
        refs={}
        steps={'truth':truth}
        if curr['vo']['valid']:
            steps['native_planar']=planar(*curr['vo']['delta'])
        for name,t in steps.items():
            camera_step=left_base@t@base_left
            refs[name]=describe(camera_step[:3,3],Rotation.from_matrix(camera_step[:3,:3]))
        fit=stereo_motion(*views[seq-1],views[seq][0],k,cal['baseline_m'],False,refs)
        camera_motion=np.eye(4)
        camera_motion[:3,:3]=Rotation.from_rotvec(fit['rotation_vector_in_previous_left_optical_rad']).as_matrix()
        camera_motion[:3,3]=fit['translation_in_previous_left_optical_m']
        base_motion=base_left@camera_motion@left_base
        output.append(dict(sequence=seq,relative_to_g=seq-g,truth_xy_yaw=project(truth),native_xy_yaw=curr['vo']['delta']
                           if curr['vo']['valid'] else None,stereo_pnp_xy_yaw=project(base_motion),
                           motion_used_xy_yaw=curr['motion_used']['delta'],source=curr['motion_used']['source'],
                           reason=curr['motion_used']['reason'],rule=curr['motion_used'].get('rejection_rule'),
                           paired_cones=len(curr['motion_used']['cone_pairs']),stereo_fit=fit))
    return dict(run=run.name,settings=decode_record((run/'setup.json').read_text())['settings'],
                first_gravity_sequence=g,calibration=cal,hood_rows_excluded=bottom,frames=frames,intervals=output)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs',nargs='+',type=Path)
    parser.add_argument('--output',required=True,type=Path)
    args=parser.parse_args()
    cv2.setNumThreads(1)
    info=dict(opencv_version=cv2.__version__,analysis_sha256=digest(Path(__file__)),
              stereo_fitter_sha256=digest(HERE/'gravity_hardware_check.py'),
              coordinates='SE(2) meters and yaw radians in the preceding vehicle base. Native reprojection uses only its logged planar components.',
              method='Previous left/right disparity and left-to-left corner flow with RANSAC PnP. Camera-to-base conversion includes the fixed translational lever arm. Fits use only raw images and calibration. Inlier reprojection residual does not bound metric error.',
              comparisons=[check(run) for run in args.runs])
    args.output.write_text(json.dumps(info,indent=2,allow_nan=False)+'\n')
