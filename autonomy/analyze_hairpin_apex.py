#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Reconstruct the east-apex failure in either archived pursuit-preview hairpin repeat.

Run from robot_sim with .local/export-tools/venv/bin/python autonomy/analyze_hairpin_apex.py
Add --repeat 2 to check the second capture, or --plot FILE to draw the plan.
The scene survey and simulated poses are used only for this offline diagnosis.
"""
import argparse
import json
import math
from pathlib import Path

from recorded_schema import decode_record

import numpy as np

from plant import Actuators, Pose, arc, step
from policy import pursuit
from policy_parameters import PARAMS, select_recorded_profile_for_cli
from score_reposition import projected_cones
from split_sensor import fixture_clearances
from variable_s import ROOT, course_archive
from stress_series.shuttle import ShuttleClearance, ShuttleProgress
import closed_loop as geometry


def rear(pose):
    x, y, yaw = pose
    return np.array([x, y]) - geometry.MID * geometry.unit_vector(yaw)


class EastBulb:
    def __init__(self, data):
        design = data['geometry']
        marks = design['landmarks']
        self.mouth = np.asarray(marks['east_mouth'])
        axis = np.asarray(marks['east_center']) - self.mouth
        axis /= np.linalg.norm(axis)
        self.axes = np.column_stack((axis, [-axis[1], axis[0]]))
        placement = data['placements']['j08']
        self.cones = placement['cones']
        self.walls = ShuttleClearance(self.cones, design, wall_records=placement['wall_cones'])
        # The designed circuit enters east on the left. This run chose the right arm.
        path = np.asarray(design['paths']['shuttle'])
        distance = np.r_[0., np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))]
        apex = np.argmax(self.local(path)[:, 0])
        self.route = path[np.abs(distance - distance[apex]) < 12.][::-1]
        self.links = np.diff(self.route, axis=0)
        self.lengths = np.linalg.norm(self.links, axis=1)
        self.station = np.r_[0., np.cumsum(self.lengths)]
        self.seam = np.asarray(self.walls.labeled_walls['east outer seam'])
        edge = self.seam[1] - self.seam[0]
        self.normal = np.array([-edge[1], edge[0]]) / np.linalg.norm(edge)
        if self.normal @ axis < 0:
            self.normal *= -1.
        # A linear functional on a polygon has its maximum at a vertex.
        self.max_vertex_outside = max(float(np.max((line - self.seam[0]) @ self.normal))
                                      for line in self.walls.labeled_walls.values())
        if self.max_vertex_outside > 1e-8:
            raise ValueError("East seam is not a supporting line for this survey.")

    def local(self, xy):
        return (np.asarray(xy) - self.mouth) @ self.axes

    def project(self, xy):
        fractions = np.clip(np.sum((xy - self.route[:-1]) * self.links, axis=1) / self.lengths**2, 0, 1)
        nearest = self.route[:-1] + fractions[:, None] * self.links
        i = np.argmin(np.linalg.norm(xy - nearest, axis=1))
        return self.station[i] + fractions[i]*self.lengths[i], math.atan2(*self.links[i, ::-1])

    def circle_pursuit(self, pose, station, radius):
        direction = geometry.unit_vector(pose[2])
        axes = np.column_stack((direction, [-direction[1], direction[0]]))
        path = (self.route[self.station >= station] - pose[:2]) @ axes
        return pursuit(np.vstack(([-geometry.MID, 0.], path)), radius)


def clearance_bound(bulb, pose, max_curvature, distance=.50):
    """Lower bound on how far any forward continuation protrudes past the supporting line."""
    theta = math.remainder(pose[2] - math.atan2(*bulb.normal[::-1]), math.tau)
    angle = abs(theta)
    upper = angle + max_curvature * distance
    if upper >= math.pi / 2:
        raise ValueError("Forward projection bound assumes all headings remain within 90 degrees.")
    # With curvature bounded along rear-axle arc length, |theta(s)| <= |theta(0)| + k*s.
    # Integrating cos(theta) bounds progress along the outward normal.
    advance = (math.sin(upper) - math.sin(angle)) / max_curvature
    lower = max(0., angle - max_curvature * distance)
    # The leading front corner's projection is concave in absolute heading on [0, pi/2].
    front = min((geometry.MID + geometry.HALF_LENGTH) * math.cos(t)
                + geometry.HALF_WIDTH * math.sin(t) for t in (lower, upper))
    inside = float((bulb.seam[0] - rear(pose)) @ bulb.normal)
    return dict(forward_travel_m=distance, initial_rear_inside_m=inside,
                heading_to_outward_normal_deg=math.degrees(theta),
                rear_advance_at_least_m=advance, body_beyond_rear_at_least_m=front,
                protrusion_at_least_m=advance + front - inside)


def survey_drive(bulb, design, prefix, cruise, max_steer, fps, *, circle_radius=None):
    """Switch to a surveyed route at the final frame of prefix and drive through the east mouth."""
    row = prefix[-1]
    pose = Pose(*row['truth_xy_yaw'])
    state = Actuators(row['plant']['speed_m_per_s'], row['plant']['steering_rad'])
    substeps = math.ceil(geometry.SUBSTEPS_PER_S / fps)
    dt = 1 / (fps * substeps)
    samples = [[pose.x, pose.y, pose.yaw]]
    counter = ShuttleProgress(design)
    for frame in prefix:
        counter.update(*frame['truth_xy_yaw'])
    while not counter.visits:
        xy = rear(samples[-1])
        station, _ = bulb.project(xy)
        if circle_radius is None:
            target = np.array([np.interp(station + .40, bulb.station, coord) for coord in bulb.route.T])
            delta = target - xy
            lateral = delta @ [-math.sin(pose.yaw), math.cos(pose.yaw)]
            steer = np.clip(math.atan2(2 * geometry.WHEELBASE_M * lateral, delta @ delta), -max_steer, max_steer)
        else:
            steer, target = bulb.circle_pursuit(samples[-1], station, circle_radius)
            if target is None:
                raise ValueError("Surveyed return has no forward pursuit-circle intersection.")
        for _ in range(substeps):
            pose, state = step(pose, state, cruise, steer, dt, 'limited')
            samples.append([pose.x, pose.y, pose.yaw])
            counter.update(*samples[-1])
        if len(samples) * dt > 25:
            raise ValueError("Survey controller failed to return to the mouth.")
    poses = np.asarray(samples)
    directions = geometry.unit_vector(poses[:, 2])
    vmax = max(cruise, row['plant']['speed_m_per_s'])
    kmax = math.tan(max_steer) / geometry.WHEELBASE_M
    # Any footprint point is within this distance of its nearest time sample.
    bound = vmax * (1 + geometry.BODY_RADIUS * kmax) * dt / 2
    result = fixture_clearances(poses, directions, np.full(len(poses)-1, bound), bulb.walls, bulb.walls.cones)
    result.update(switched_at_frame=row['sequence'], cruise_m_per_s=cruise,
                  time_to_mouth_s=(len(poses)-1)*dt, visit=counter.visits[0])
    if circle_radius is None:
        result['lookahead_along_route_m'] = .40
    else:
        result['lookahead_circle_radius_m'] = circle_radius
    return poses, result


def evidence(bulb, row):
    pose = row['truth_xy_yaw']
    heading = geometry.unit_vector(pose[2])
    axes = np.column_stack((heading, [-heading[1], heading[0]]))
    station, tangent = bulb.project(rear(pose))
    steer, target = bulb.circle_pursuit(pose, station, row['policy']['lookahead_m'])
    chain = []
    for ident in row['policy'].get('boundary_cone_ids', []):
        xy = next(t['xy'] for t in row['policy']['cone_estimates'] if t['cone_id'] == ident)
        world = pose[:2] + axes @ xy
        distances = np.linalg.norm(bulb.walls.cones - world, axis=1)
        i = int(np.argmin(distances))
        cone = bulb.cones[i]
        chain.append(dict(cone_id=ident, row=cone['row'], index=cone['index'], residual_m=distances[i]))
    return dict(sequence=row['sequence'], chain=chain, survey_circle_target_base_xy_m=target,
                survey_circle_steering_deg=math.degrees(steer),
                yaw_minus_survey_tangent_deg=math.degrees(math.remainder(pose[2]-tangent, math.tau)),
                body_row_gap_m=bulb.walls.wall_distances(np.asarray(pose[:2]), heading)[0],
                body_flange_gap_m=geometry.cone_gaps(np.atleast_2d(pose[:2]), np.atleast_2d(heading),
                                                      bulb.walls.cones)[0])


def sightlines(bulb, row, rig, physical_pan):
    """Cone-center projection through the calibrated RGB lens; detector matches are separate."""
    x, y, yaw = row['truth_xy_yaw']
    heading = geometry.unit_vector(yaw)
    axes = np.column_stack((heading, [-heading[1],heading[0]]))
    base = (bulb.walls.cones - [x,y]) @ axes
    from_pivot = base - PARAMS.pan.pivot_xyz_m[:2]
    xyz = np.column_stack((bulb.walls.cones, np.full(len(base), .04)))
    truth = dict(xyz_m=[x,y,0.], rpy_rad=[0.,0.,yaw])
    current = projected_cones(rig, truth, xyz, pan_rad=physical_pan)[0]
    left = projected_cones(rig, truth, xyz, pan_rad=math.radians(PARAMS.pan.limit_deg))[0]
    visible_at_left_hold = {'east inner bulb divider': (1,3), 'left outer': (50,51)}
    points = []
    for i,c in enumerate(bulb.cones):
        if c['index'] in visible_at_left_hold.get(c['row'], ()):
            points.append(dict(row=c['row'], index=c['index'], chassis_x_m=base[i,0],
                               shaft_bearing_deg=math.degrees(math.atan2(*from_pivot[i, ::-1])),
                               center_projects_at_actual_pan=bool(i in current),
                               center_projects_at_left_limit=bool(i in left)))
    return dict(sequence=row['sequence'], actual_pan_deg=math.degrees(physical_pan), cones=points)


def draw(path, bulb, rows, first_single, first_stop, rest, oracle, kmax, limit):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    ink, gray, blue, green, orange, purple = '#1f3038', '#829297', '#285f92', '#087865', '#ac4817', '#74437b'
    plt.rcParams.update({'font.size': 10, 'text.color': ink, 'axes.labelcolor': ink})
    fig, axs = plt.subplots(1, 2, figsize=(10.8, 5.6), layout='constrained')
    for ax, xlim, ylim in zip(axs, ((6.15, 9.05), (7.43, 9.2)), ((-1.43, 1.50), (-.94, .86))):
        ax.set_aspect('equal')
        ax.set_xlim(*xlim)
        ax.set_ylim(*ylim)
        ax.grid(color='#e5eaeb', linewidth=.65)
        ax.set_axisbelow(True)
        ax.spines[['top', 'right']].set_visible(False)
        ax.set_xlabel('Distance along east bulb axis (m)')
        ax.set_ylabel('Left of entry axis (m)')
        for label, line in bulb.walls.labeled_walls.items():
            ax.plot(*bulb.local(line).T, color=gray, lw=1.25, zorder=1)
        ax.scatter(*bulb.local(bulb.walls.cones).T, marker='^', s=39, color=blue, zorder=4)
        ax.plot(*bulb.local(bulb.route).T, color=gray, lw=1.65, ls=':', label='Surveyed rear-axle route')

    left, right = axs
    left.set_title('The fitted row crosses the lane', loc='left', fontweight='bold')
    tail = np.array([rear(row['truth_xy_yaw']) for row in rows[:rest+1]])
    left.plot(*bulb.local(tail).T, color=ink, lw=2.8, label='Recorded rear axle')
    oracle_rear = oracle[:, :2] - geometry.MID * geometry.unit_vector(oracle[:, 2])
    left.plot(*bulb.local(oracle_rear).T, color=green, ls='--', lw=2.4, label=f"Survey drive from frame {rows[first_stop]['sequence']}")
    midpoint = rows[first_stop-1]
    previous = rows[first_single]
    label_offsets = {('east inner bulb divider', 5):(-24,10), ('east inner bulb divider', 4):(-6,-16),
                     ('east inner bulb divider', 3):(-20,10), ('left outer', 51):(7,2)}
    for row, ls in ((previous, ':'), (midpoint, '-')):
        mapped = evidence(bulb, row)['chain']
        points = np.asarray([next(c['xy'] for c in bulb.cones if (c['row'], c['index']) == (v['row'], v['index']))
                             for v in mapped])
        left.plot(*bulb.local(points).T, color=orange, ls=ls, lw=2.6,
                  label='Selected boundary cones' if row is midpoint else None)
        for v, xy in zip(mapped, points):
            offset = label_offsets.pop((v['row'],v['index']), None)
            if offset is not None:
                left.annotate(str(v['cone_id']), bulb.local(xy), xytext=offset,
                              textcoords='offset points', color=orange, weight='bold')
    end = bulb.local(tail[-1])
    left.scatter(*end, s=34, color=ink, zorder=5)
    left.annotate('Rest', end, xytext=(6,-15), textcoords='offset points', color=ink)
    switch = bulb.local(rear(rows[first_stop]['truth_xy_yaw']))
    left.scatter(*switch, s=32, facecolor='white', edgecolor=green, linewidth=1.6, zorder=5)
    left.annotate(str(rows[first_stop]['sequence']), switch, xytext=(-18, -19), textcoords='offset points',
                  weight='bold', color=green, arrowprops=dict(arrowstyle='-', color=green, lw=.8))
    left.text(6.24, .84, 'Return arm  ←', color=green, weight='bold')
    left.text(6.24, -.96, 'Entry arm  →', color=ink, weight='bold')
    left.legend(loc='upper center', bbox_to_anchor=(.5, -.15), ncol=2, fontsize=8.5, frameon=False)

    right.set_title('Forward reach from the stopped pose', loc='left', fontweight='bold')
    pose = Pose(*rows[rest]['truth_xy_yaw'])
    ds = limit['forward_travel_m']
    arc_poses = np.array([[p.x, p.y, p.yaw] for p in (arc(pose, s, kmax) for s in np.linspace(0., ds, 81))])
    rear_path = arc_poses[:,:2] - geometry.MID*geometry.unit_vector(arc_poses[:,2])
    seam = bulb.local(bulb.seam)
    extended = np.array([seam[0] + t*(seam[1]-seam[0]) for t in (-2, 3)])
    right.plot(*extended.T, color=purple, lw=2, ls=(0,(4,2)), label='Outer seam supporting line')
    right.plot(*bulb.local(rear_path).T, color=orange, lw=2.1)
    for state, color, label in ((arc_poses[0], ink, 'Footprint at rest'), (arc_poses[-1], orange, 'Instant full left lock over 0.50 m')):
        direction = geometry.unit_vector(state[2])
        normal = np.array([-direction[1],direction[0]])
        corners = [state[:2] + u*geometry.HALF_LENGTH*direction + v*geometry.HALF_WIDTH*normal
                   for u,v in ((1,1),(1,-1),(-1,-1),(-1,1))]
        right.fill(*bulb.local(corners).T, color=color, alpha=.12)
        right.plot(*bulb.local(corners+[corners[0]]).T, color=color, lw=1.8, label=label)
        right.scatter(*bulb.local(rear(state)), s=20, color=color, zorder=5)
    right.text(.97, .96, f"At least {100*limit['protrusion_at_least_m']:.1f} cm\nbeyond the row",
               transform=right.transAxes, ha='right', va='top', weight='bold', color=purple)
    right.legend(loc='upper center', bbox_to_anchor=(.5,-.15), fontsize=8.5, frameon=False)
    fig.savefig(path, dpi=175, bbox_inches='tight')
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--repeat', type=int, choices=(1,2), default=1)
    parser.add_argument('--plot', type=Path)
    args = parser.parse_args()
    metadata = ROOT / f'.local/pan-pursuit-search/hairpin-pursuit-preview-{args.repeat}.json'
    run = ROOT / decode_record(metadata.read_text())['run']
    select_recorded_profile_for_cli(run)
    settings = decode_record((run/'setup.json').read_text())['settings']
    data = course_archive(settings['course'], settings['cone_layout'])
    bulb = EastBulb(data)
    max_steer = PARAMS.pursuit.max_steering_rad
    kmax = math.tan(max_steer) / PARAMS.vehicle.wheelbase_m
    with (run/'frames.jsonl').open() as source:
        rows = [decode_record(line) for line in source]
    first_single = next(i for i,r in enumerate(rows) if r['policy']['reason']=='supported_boundary_row')
    first_stop = next(i for i in range(first_single,len(rows)) if rows[i]['command']['speed_m_per_s']==0)
    rest = next(i for i in range(first_stop,len(rows)) if rows[i]['plant']['speed_m_per_s'] < 1e-8)
    measured = [evidence(bulb, rows[i]) for i in (first_single,first_stop-1,first_stop,rest)]
    with (run/'pan-truth.jsonl').open() as source:
        pan = {entry['sequence']:entry['pan_angle_rad'] for entry in map(decode_record,source)}
    rig = rows[0]['camera_calibration']
    views = [sightlines(bulb, rows[n-1], rig, pan[n]) for n in (320,348,410)]
    bounds = [(rows[i]['sequence'],clearance_bound(bulb,rows[i]['truth_xy_yaw'],kmax))
              for i in range(first_stop,rest+1)]
    oracle, outcome = survey_drive(bulb, data['geometry'], rows[:first_stop+1], settings['speed_m_per_s'],
                                   max_steer, settings['fps'])
    _, early = survey_drive(bulb, data['geometry'], rows[:first_single+1], settings['speed_m_per_s'],
                            max_steer, settings['fps'], circle_radius=rows[first_single]['policy']['lookahead_m'])
    report = dict(run=run.name, max_steer_rad=max_steer, min_rear_radius_m=1/kmax,
                  seam_max_vertex_outside_m=bulb.max_vertex_outside, measured=measured, sightlines=views,
                  first_positive_half_metre_bound=next(n for n,b in bounds if b['protrusion_at_least_m']>0),
                  stopped_pose_bound=bounds[-1][1], survey_drive=outcome, early_survey_drive=early)
    print(json.dumps(report, indent=2, allow_nan=False))
    if args.plot:
        draw(args.plot, bulb, rows, first_single, first_stop, rest, oracle, kmax, bounds[-1][1])


if __name__ == '__main__':
    main()
