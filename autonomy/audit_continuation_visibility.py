#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Project the lost original shuttle anchor into the RGB image over each continuation episode."""
import argparse
import ast
import json
from pathlib import Path
import re

import numpy as np

from variable_s import ROOT, course_archive


def rotation(yaw):
    return np.array([[np.cos(yaw), -np.sin(yaw)], [np.sin(yaw), np.cos(yaw)]])


def audit(run, mesh):
    settings = json.loads((run/'setup.json').read_text())['settings']
    course = settings['course']
    if not course.startswith('double-turnaround-'):
        raise ValueError('This diagnostic uses the double-turnaround shuttle survey')
    placement = course_archive(course, settings['cone_layout'])['placements'][course.rsplit('-', 1)[1]]
    cones = placement['cones']
    with (run/'pan-truth.jsonl').open() as stream:
        shaft = {r['sequence']: r['pan_angle_rad'] for r in map(json.loads, stream)}
    episodes, episode = [], []
    with (run/'frames.jsonl').open() as stream:
        for row in map(json.loads, stream):
            if row['sequence'] == 1:
                rgb = row['camera_calibration']['rgb']
            if row['policy']['path_mode'] == 'path_continuation':
                episode.append(row)
            elif episode:
                if row['policy']['state'] == 'stopped':
                    tracks = {t['id']:t for t in row['policy']['tracks']}
                    for i in episode[-1]['policy']['continuation_current_ids']:
                        if i not in tracks or tracks[i]['unseen_s'] == 0.:
                            continue
                        center = np.array(row['truth_xy_yaw'][:2])
                        estimated = center + rotation(row['truth_xy_yaw'][2]) @ tracks[i]['xy']
                        cone = min(cones, key=lambda c: np.linalg.norm(c['xy']-estimated))
                        captures = []
                        for capture in [*episode,row]:
                            p = capture['pan']
                            if abs(shaft[capture['sequence']]-p['estimated_angle_rad']) > 1e-8:
                                raise ValueError('Pan calibration does not match simulated shaft angle')
                            pose = capture['truth_xy_yaw']
                            base = mesh.copy()
                            base[:, :2] = (mesh[:, :2] + cone['xy'] - pose[:2]) @ rotation(pose[2])
                            tf = np.asarray(p['base_from_rgb'])
                            optical = (base-tf[:3, 3]) @ tf[:3, :3]
                            if np.any(optical[:, 2] <= 0):
                                raise ValueError('Cone intersects the RGB camera plane')
                            u = rgb['fx']*optical[:, 0]/optical[:, 2] + rgb['cx']
                            track = next(t for t in capture['policy']['tracks'] if t['id'] == i)
                            captures.append(dict(sequence=capture['sequence'], seen=track['unseen_s']==0.,
                                                 u_min_px=float(u.min()), u_max_px=float(u.max())))
                        episodes.append(dict(track_id=i, row=cone['row'], cone_index=cone['index'],
                                             survey_match_distance_m=float(np.linalg.norm(cone['xy']-estimated)),
                                             captures=captures))
                episode = []
    return dict(run=run.name, course=course, layout=settings['cone_layout'], adaptive=settings['adaptive'],
                image_width_px=rgb['width'], episodes=episodes)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs', type=Path, nargs='+')
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    model = (ROOT/'models/blue_cone.usda').read_text()
    vertices = re.search(r'^\s*point3f\[\] points = (\[.*\])$', model, re.MULTILINE)
    mesh = np.asarray(ast.literal_eval(vertices.group(1)), dtype=float)
    results = dict(method='Projection of the surveyed cone mesh using the recorded vehicle pose, calibrated RGB intrinsics and exposure-time pan transform. Coordinates left of pixel zero fall outside the image.', runs=[audit(r, mesh) for r in args.runs])
    args.output.write_text(json.dumps(results, indent=2)+'\n')


if __name__ == '__main__':
    main()
