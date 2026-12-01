# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Compare recorded and alternative pan directions at the same poses as a cone row returns."""
import argparse
import json
import math
import tomllib
from pathlib import Path

from recorded_schema import current_profile_bytes, decode_record

import numpy as np

from pan_servo import PAN_LIMIT_RAD
from score_reposition import projected_cones
from cone_track import HEIGHT_M
from variable_s import ROOT, SReference


def inspect(record, far_m=None):
    folder = ROOT / record['run']
    cfg = decode_record((folder/'setup.json').read_text())['settings']
    profile = tomllib.loads(current_profile_bytes((folder/'policy_parameters.toml').read_bytes()).decode())
    detector = profile['detector']
    cone_estimation = profile['cone_estimation']
    depth_range = detector['min_depth_m'], detector['max_depth_m']
    survey = SReference(cfg['course'], cfg['cone_layout'])
    xyz = np.array([[*cone['xy'], HEIGHT_M/2] for cone in survey.cones])
    known = np.array([c['row'] == 'left continuous outer' for c in survey.cones])
    returning = np.array([c['row'] == 'right exit outer' for c in survey.cones])
    if not (np.any(known) and np.any(returning)):
        raise ValueError('Expected a continuous left row and a returning right row')
    with (folder/'pan-truth.jsonl').open() as fh:
        pans = {row['sequence']:row['pan_angle_rad'] for row in map(decode_record, fh)}
    first = {}
    near_m = 2.
    grid = np.deg2rad(np.arange(-round(math.degrees(PAN_LIMIT_RAD)),round(math.degrees(PAN_LIMIT_RAD))+1,5))
    with (folder/'frames.jsonl').open() as stream:
        for row in map(decode_record,stream):
            seq = row['sequence']
            if seq == 1:
                rig = row['camera_calibration']
                if abs(pans[seq]) > 1e-8:
                    raise ValueError('The calibration reference must have neutral pan')
            x,y,yaw = row['truth_xy_yaw']
            heading = np.array([math.cos(yaw), math.sin(yaw)])
            delta = xyz[:,:2] - [x,y]
            dist = np.linalg.norm(delta,axis=1)
            longitudinal = delta @ heading
            lateral = delta @ [-heading[1], heading[0]]
            foreground = ((longitudinal > profile['observation']['min_forward_m'])
                          & (longitudinal >= cone_estimation['observation_min_x_m'])
                          & (longitudinal <= cone_estimation['observation_max_x_m'])
                          & (np.abs(lateral) <= cone_estimation['observation_max_abs_y_m']))
            if far_m is not None:
                foreground &= dist <= far_m
            if not np.any(returning & foreground):
                continue
            truth = dict(xyz_m=[x,y,0.], rpy_rad=[0.,0.,yaw])
            pan = pans[seq]
            trials = [('recorded', pan)]
            # Try the recorded angle first on a tie, then the smallest change from it.
            trials += [('best_sampled', p) for p in sorted({pan,*grid},key=lambda p:abs(p-pan))]
            for label, angle in trials:
                if label in first and label+'_with_near_row' in first:
                    continue
                visible, _ = projected_cones(rig, truth, xyz, pan_rad=angle, depth_range_m=depth_range,
                                             pan_pivot_m=profile['pan']['pivot_xyz_m'])
                eligible = visible[foreground[visible]]
                return_ids = eligible[returning[eligible]]
                if not len(return_ids):
                    continue
                n_near = int(np.count_nonzero(known[eligible] & (dist[eligible] <= near_m)))
                details = dict(capture=seq,time_s=row['simulation_time_s'],pan_deg=math.degrees(angle),
                               returning_centers=len(return_ids),near_known_centers=n_near,
                               nearest_return_center_m=float(np.min(dist[return_ids])))
                first.setdefault(label,details)
                if n_near >= 2:
                    first.setdefault(label+'_with_near_row',details)
            if len(first) == 4:
                break
    return dict(run=record['run'], camera_radius_m=record['camera_radius_m'],planar_range_limit_m=far_m,first=first)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--batch',type=Path,default=ROOT/'.local/camera-preview-study')
    parser.add_argument('--output',type=Path,default=ROOT/'docs/camera-preview-study/return-visibility.json')
    args=parser.parse_args()
    records = [decode_record((args.batch/f'transition-{radius:.1f}.json').read_text()) for radius in (.5,1.,1.5)]
    runs = [inspect(record, cap) for record in records for cap in (None,4.)]
    method=('Earliest forward, projected returning right-row cone center, with and without a 4 m planar cap from the '
            'chassis origin. The paired measure also needs two continuous left-row centers within 2 m in '
            'the same exposure. Uses the calibrated RGB view, recorded detector optical-depth window and chassis-frame observation bounds. '
            'Alternative views are evaluated offline at each recorded pose with instantaneous pan from -60 '
            'to +60 degrees at 5-degree increments plus the actual shaft angle. Does not simulate '
            'occlusion, stereo depth, detector acceptance, servo slew or a changed vehicle trajectory.')
    args.output.write_text(json.dumps(dict(method=method,runs=runs),indent=2,allow_nan=False)+'\n')


if __name__ == '__main__':
    main()
