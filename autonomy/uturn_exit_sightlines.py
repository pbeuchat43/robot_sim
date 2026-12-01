# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Compare turn-side pan angles at recorded J08 car poses using calibrated cone-center projection."""
import argparse
import json
import math
from pathlib import Path

from recorded_schema import decode_record

import numpy as np

from analyze_hairpin_apex import rear
from cone_track import HEIGHT_M
from pan_servo import PAN_LIMIT_RAD, recorded_pan_pivot
from policy_parameters import PARAMS
from score_reposition import projected_cones
from variable_s import ROOT, course_archive


def analyze(record, design, cones):
    end = record['end']
    # A right entry turns left, and a left entry turns right, in the local mouth frame.
    turn = 1 if record['visit']['entry_arm'] == 'right' else -1
    center = np.asarray(design['landmarks'][end+'_center'])
    axis = center - design['landmarks'][end+'_mouth']
    axis /= np.linalg.norm(axis)
    across = turn * np.array([-axis[1], axis[0]])
    coordinates = np.array([c['nominal'] for c in cones]) - center
    q, lateral = coordinates @ axis, coordinates @ across
    outer = np.array([c['row'].endswith(' outer') for c in cones])
    arc = np.array([c.get('density') == 'uniform outer arc' for c in cones])
    far_arc = set(np.flatnonzero(arc & (q > 0) & (lateral > 0)))
    after_tangent = np.flatnonzero(outer & ~arc & (q < 0) & (lateral > 0))
    first_two = set(after_tangent[np.argsort(-q[after_tangent])[:2]])
    assert len(first_two) == 2 and len(far_arc) == 7
    xyz = np.array([[*c['xy'], HEIGHT_M / 2] for c in cones])

    directory = ROOT / record['run']
    pivot = recorded_pan_pivot(directory, decode_record((directory/'setup.json').read_text()))
    frames = [decode_record(line) for line in (directory/'frames.jsonl').read_text().splitlines()]
    pan = {v['sequence']:v['pan_angle_rad'] for v in
           map(decode_record,(directory/'pan-truth.jsonl').read_text().splitlines())}
    rig = frames[0]['camera_calibration']
    assert abs(pan[frames[0]['sequence']]) < 1e-8
    rear_xy = np.array([rear(f['truth_xy_yaw']) for f in frames]) - center
    axial = rear_xy @ axis
    start = next(i for i in range(1,len(frames)) if axial[i-1] < 0 <= axial[i])
    progress_deg = np.degrees(np.arctan2(axial, -(rear_xy @ across)))
    successful = record['outcome'] == 'returned'
    if successful:
        endpoint = min((i for i in range(start,len(frames)) if axial[i] >= 0),
                       key=lambda i:abs(progress_deg[i]-90.))
    else:
        endpoint = next(i for i in range(start,len(frames)) if frames[i]['command']['speed_m_per_s'] == 0.)
    first = {}
    for i in range(start,endpoint+1):
        row = frames[i]
        x,y,yaw = row['truth_xy_yaw']
        chassis_x = (xyz[:,:2] - [x,y]) @ [math.cos(yaw),math.sin(yaw)]
        forward = chassis_x > PARAMS.observation.min_forward_m
        truth = dict(xyz_m=[x,y,0.],rpy_rad=[0.,0.,yaw])
        seq = row['sequence']
        views = {}
        for name,angle in [('recorded',pan[seq]), ('full_inward',turn*PAN_LIMIT_RAD)]:
            visible,_ = projected_cones(rig,truth,xyz,pan_rad=angle,pan_pivot_m=pivot)
            eligible = set(visible[forward[visible]])
            views[name] = dict(pan_deg=math.degrees(angle), outer_after_tangent=len(eligible & first_two),
                               far_half_outer_arc=len(eligible & far_arc))
            if name not in first and eligible & first_two:
                first[name] = dict(capture=seq,progress_deg=float(progress_deg[i]))
    markers = [dict(row=cones[k]['row'], index=cones[k]['index'], xy=cones[k]['xy'],
                    endpoint_chassis_x_m=float(chassis_x[k])) for k in sorted(first_two)]
    return dict(end=end,lookahead_m=record['lookahead_m'],run=record['run'],exit_cones=markers,
                endpoint='nose' if successful else 'first zero command',capture=seq,
                progress_deg=float(progress_deg[endpoint]),views=views,first_exit_marker=first)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--study',type=Path,default=ROOT/'docs/uturn-lookahead/results.json')
    parser.add_argument('--output',type=Path,default=ROOT/'docs/uturn-lookahead/exit-sightlines.json')
    args=parser.parse_args()
    study=decode_record(args.study.read_text())
    archive=course_archive(study['course'],'smooth-outer')
    records=[r for r in study['runs'] if r['layout']=='marked' and r['lookahead_m'] in (.5,1.)]
    runs=[analyze(r,archive['geometry'],archive['placements']['j08']['cones']) for r in records]
    args.output.write_text(json.dumps(dict(
        method='Calibrated RGB projection of surveyed half-height cone centers at recorded poses, with 0.15–4.5 m optical depth and positive chassis X. The two exit markers are the first two outer cones after the outgoing tangent. From first tangent crossing through the nose (0.5 m) or first zero speed request (1.0 m). Counts are geometric and do not model cone occlusion, detection or steering responses.',
        runs=runs),indent=2,allow_nan=False)+'\n')


if __name__ == '__main__':
    main()
