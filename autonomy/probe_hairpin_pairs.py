# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Test a short steering command toward each visible cone-pair midpoint at the east bulb.

The continuation uses the surveyed route to ask whether a good exit was still
possible after that command. It is an offline diagnostic for the recorded drive.
"""
from itertools import combinations
import json
import math

from recorded_schema import decode_record

import numpy as np

from analyze_hairpin_apex import EastBulb, survey_drive
from plant import Actuators, Pose, step
from policy_parameters import PARAMS, select_recorded_profile_for_cli
from split_sensor import fixture_clearances
from variable_s import ROOT, course_archive
import closed_loop as geometry


def points_at(row, bulb):
    """Use recorded RGB-D points and identify them against surveyed cone centers."""
    origin = np.array(row['truth_xy_yaw'][:2])
    direction = geometry.unit_vector(row['truth_xy_yaw'][2])
    axes = np.column_stack([direction, [-direction[1], direction[0]]])
    labels = {'east inner bulb divider': 'D', 'left outer': 'L', 'right outer': 'R'}
    points = {}
    for point in np.asarray(row['observations']):
        where = origin + axes @ point
        distances = np.linalg.norm(bulb.walls.cones - where, axis=1)
        i = np.argmin(distances)
        cone = bulb.cones[i]
        if distances[i] > .08:
            raise ValueError('Observed point has no nearby surveyed cone')
        points[labels[cone['row']] + str(cone['index'])] = point
    if row['sequence'] == 410:
        # Both appear in the original RGB and lie behind the chassis origin.
        # Give this hypothetical selector their exact positions as an advantage.
        for cone in bulb.cones:
            if cone['row'] == 'east inner bulb divider' and cone['index'] in (1, 3):
                key = 'D' + str(cone['index'])
                assert key not in points
                points[key] = (cone['xy'] - origin) @ axes
    if len(points) != 4:
        raise ValueError('Expected four identified visible cones at this capture')
    return points


def probe(prefix, bulb, design, target, frames, fps, speed, steering_limit):
    row = prefix[-1]
    pose = Pose(*row['truth_xy_yaw'])
    state = Actuators(row['plant']['speed_m_per_s'], row['plant']['steering_rad'])
    dx, dy = target + [geometry.MID, 0.]
    if dx <= 0.:
        return dict(behind_rear_axle=True)
    initial = math.atan2(2 * geometry.WHEELBASE_M * dy, dx*dx + dy*dy)
    steering = min(steering_limit, max(-steering_limit, initial))
    n = math.ceil(geometry.SUBSTEPS_PER_S / fps)
    dt = 1 / (fps * n)
    poses = [row['truth_xy_yaw']]
    for _ in range(frames * n):
        pose, state = step(pose, state, speed, steering, dt, 'limited')
        poses.append([pose.x, pose.y, pose.yaw])
    poses = np.asarray(poses)
    bound = speed * (1 + geometry.BODY_RADIUS * math.tan(steering_limit) / geometry.WHEELBASE_M) * dt / 2
    outward = fixture_clearances(poses, geometry.unit_vector(poses[:, 2]),
                                 np.full(len(poses)-1, bound), bulb.walls, bulb.walls.cones)
    # Carry the actual endpoint speed, steering and pose into the same reference
    # driver for every pair. Preserve the recorded entry arm in the route scorer.
    simulated = [dict(truth_xy_yaw=p.tolist()) for p in poses[1:]]
    simulated[-1].update(sequence=row['sequence'] + frames, plant=state.telemetry('limited'))
    _, after = survey_drive(bulb, design, prefix + simulated, speed, steering_limit, fps)
    row_gap = min(outward['minimum_swept_row_margin_m'], after['minimum_swept_row_margin_m'])
    flange_gap = min(outward['minimum_swept_body_to_cone_flange_m'], after['minimum_swept_body_to_cone_flange_m'])
    return dict(requested_steer_deg=math.degrees(steering), pulse_row_gap_m=outward['minimum_swept_row_margin_m'],
                pulse_flange_gap_m=outward['minimum_swept_body_to_cone_flange_m'],
                complete_row_gap_m=row_gap, complete_flange_gap_m=flange_gap,
                sampled_row_intersection=bool(outward['sampled_row_intersection'] or after['sampled_row_intersection']),
                clear_return=bool(after['visit']['legal_return'] and min(row_gap, flange_gap) > 0))


def main():
    meta = decode_record((ROOT/'.local/pan-pursuit-search/hairpin-pursuit-preview-1.json').read_text())
    run = ROOT/meta['run']
    select_recorded_profile_for_cli(run)
    cfg = decode_record((run/'setup.json').read_text())['settings']
    data = course_archive(cfg['course'], cfg['cone_layout'])
    bulb = EastBulb(data)
    rows = [decode_record(line) for line in (run/'frames.jsonl').read_text().splitlines()]
    report = dict(run=meta['run'], speed_m_per_s=cfg['speed_m_per_s'], fps=cfg['fps'], captures={})
    for seq in (348, 410):
        points = points_at(rows[seq-1], bulb)
        outcomes = {}
        for a, b in combinations(sorted(points), 2):
            target = (points[a] + points[b]) / 2
            pulses = {}
            for n in (3, 6):
                pulses[f'{n}_frames'] = probe(rows[:seq], bulb, data['geometry'], target, n, cfg['fps'],
                                              cfg['speed_m_per_s'], PARAMS.pursuit.max_steering_rad)
            outcomes[f'{a}–{b}'] = pulses
        report['captures'][seq] = outcomes
    print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
