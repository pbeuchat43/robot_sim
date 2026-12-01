#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Plot the centered 0.5 m smooth-outer decisions from their recorded telemetry."""
import argparse
from itertools import groupby
import json
from pathlib import Path
import tomllib

from recorded_schema import current_profile_bytes, decode_record

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
import numpy as np

from pan_servo import panned_transform
from policy import rotation
from variable_s import ROOT, course_archive
from stress_series.shuttle import ShuttleClearance


DEST = ROOT / "docs/uturn-lookahead"
INK, MUTED, SURVEY = "#203947", "#516671", "#99a7ae"
MEMORY, NEW, VIEW, GATE, PLAN = "#a35017", "#08796c", "#674d89", "#4c73a1", "#167b87"
LIMITS = [(-.8, 1.83), (-1.05, 1.52), (-3.95, 1.44)]
YLIM = (-1.68, 1.68)


def read_json(path):
    return decode_record(path.read_text())


def detector_points(raw, cfg):
    """Apply the policy's capture-level range and near-duplicate filters (policy.step)."""
    kept = []
    for point in np.asarray(raw):
        if (np.all(np.isfinite(point)) and cfg['observation_min_x_m'] <= point[0] <= cfg['observation_max_x_m']
                and abs(point[1]) <= cfg['observation_max_abs_y_m']
                and all(np.linalg.norm(point - p) >= cfg['duplicate_distance_m'] for p in kept)):
            kept.append(point)
    return kept


class TurnMap:
    def __init__(self, archive, end):
        design = archive['geometry']
        self.center = np.array(design['landmarks'][end + '_center'])
        along = self.center - design['landmarks'][end + '_mouth']
        along /= np.linalg.norm(along)
        self.axes = np.column_stack((along, [-along[1], along[0]]))
        placement = archive['placements']['j08']
        self.cones = placement['cones']
        walls = ShuttleClearance(self.cones, design, wall_records=placement['wall_cones'])
        self.points = self.local(walls.cones)
        self.walls = [self.local(w) for w in walls.labeled_walls.values()]

    def local(self, world_xy):
        return (np.asarray(world_xy) - self.center) @ self.axes

    def match(self, point):
        distances = np.linalg.norm(self.points - point, axis=1)
        i, j = np.argsort(distances)[:2]
        if distances[i] > .10 or distances[j] - distances[i] < .05:
            return None
        cone = self.cones[i]
        return dict(source_index=cone['source_index'], row=cone['row'], index=cone['index'],
                    distance_m=float(distances[i]), uniform_outer_arc=cone['density'] == 'uniform outer arc',
                    xy_m=self.points[i].tolist())


def in_rgb(points, position, heading, turn, cam, intrinsics):
    """Project the z=0.04 m cone-center plane through the physical panned RGB lens."""
    world = np.asarray(points) @ turn.axes.T + turn.center
    base = (world - position) @ rotation(heading)
    xyz = np.column_stack((base, np.full(len(base), .04)))
    opt = (xyz - cam[:3, 3]) @ cam[:3, :3]
    u = opt[:, 0] * intrinsics['fx'] + opt[:, 2] * intrinsics['cx']
    v = opt[:, 1] * intrinsics['fy'] + opt[:, 2] * intrinsics['cy']
    z = opt[:, 2]
    return (z > 0) & (u >= 0) & (u < intrinsics['width']*z) & (v >= 0) & (v < intrinsics['height']*z)


def draw_view(ax, position, heading, turn, camera, rig):
    xs = np.linspace(*LIMITS[0], 240)
    ys = np.linspace(*YLIM, 240)
    xx, yy = np.meshgrid(xs, ys)
    mask = in_rgb(np.column_stack((xx.ravel(), yy.ravel())), position, heading, turn, camera, rig['rgb'])
    ax.contourf(xx, yy, mask.reshape(xx.shape), levels=[.5, 1.5], colors=['#ede9f4'], zorder=-3)


def arrow(ax, start, end, color, width=1.5):
    ax.annotate('', xy=end, xytext=start,
                arrowprops=dict(arrowstyle='-|>', color=color, lw=width, mutation_scale=12,
                                shrinkA=0, shrinkB=0), zorder=10)


def decision_panel(ax, turn, end, rows, pan, n, stage, cfg):
    row = rows[n]
    x, y, yaw = row['truth_xy_yaw']
    decision = row['policy']
    rig = rows[1]['camera_calibration']
    cam = panned_transform(rig['base_from_rgb'], pan[n], np.array(cfg['pan']['pivot_xyz_m']))
    to_map = lambda xy: turn.local(np.asarray(xy) @ rotation(yaw).T + [x, y])
    by_id = {t['cone_id']: t for t in decision['cone_estimates']}
    w = cfg['vehicle']
    rear_x = -w['wheelbase_m']/2
    rear = to_map([rear_x, 0])
    angle = np.degrees(np.arctan2(rear[0], (-1 if end == 'east' else 1) * rear[1]))
    ax.set_aspect('equal')
    ax.set_xlim(*LIMITS[stage])
    ax.set_ylim(*YLIM)
    ax.axis('off')
    if stage == 0:
        draw_view(ax, [x, y], yaw, turn, cam, rig)
    for wall in turn.walls:
        ax.plot(*wall.T, lw=1.0, c='#b7c1c6', zorder=-1)
    ax.scatter(*turn.points.T, s=19, c=SURVEY, marker='^', edgecolors='none', zorder=1)

    poses = np.array([r['truth_xy_yaw'] for seq, r in rows.items() if seq <= n])
    rears = poses[:, :2] + rear_x * np.column_stack((np.cos(poses[:, 2]), np.sin(poses[:, 2])))
    ax.plot(*turn.local(rears).T, c=INK, lw=2.0, zorder=2)
    path = to_map(decision['path'])
    ax.plot(*path.T, color=PLAN, lw=2.1, ls=(0, (3, 1.5)), zorder=5)

    ages = []
    ids = decision.get('boundary_cone_ids', []) if stage == 0 else sorted({i for gate in decision['gate_cone_ids'] for i in gate})
    for i in ids:
        t = by_id[i]
        point = to_map(t['xy'])
        match = turn.match(point)
        if match is None:
            raise ValueError(f"No unambiguous survey match for {end} capture {n}, cone estimate {i}")
        rec = dict(cone_id=i, xy_m=point.tolist(), unseen_s=t['unseen_s'], survey=match)
        ages.append(rec)
        if stage == 0:
            now = t['unseen_s'] == 0
            last_update = max(seq for seq, previous in rows.items() if seq <= n and
                              any(cone_estimate['cone_id'] == i and cone_estimate['unseen_s'] == 0 for cone_estimate in previous['policy']['cone_estimates']))
            if not np.isclose(t['unseen_s'], row['simulation_time_s'] - rows[last_update]['simulation_time_s']):
                raise ValueError(f"Cone estimate {i} age differs from update history at capture {n}")
            rec['last_update_capture'] = last_update
            ink = NEW if now else MEMORY
            ax.scatter(*point, s=50, marker='o', ec=ink, fc=ink if now else 'white', lw=1.7, zorder=7)
            # Place ages radially outside the survey so they follow the selected row.
            sign = 1 if end == 'east' else -1
            offset = (7, 0) if abs(point[1]) < .6 else (5, 6*sign)
            if now:
                offset = (-4, 9*sign)
            ax.annotate(f"{t['unseen_s']:.2f}", point, xytext=offset, textcoords='offset points',
                        ha='center' if now else 'left', va='bottom' if sign > 0 and abs(point[1]) >= .6 else
                        ('top' if sign < 0 and abs(point[1]) >= .6 else 'center'), color=ink, fontsize=9.5,
                        weight='bold' if now else 'normal', zorder=8)
            rec['survey_center_in_rgb'] = bool(in_rgb([match['xy_m']], [x, y], yaw, turn, cam, rig['rgb'])[0])
        else:
            ax.scatter(*point, s=19, marker='o', ec=GATE, fc='white', lw=1.25, zorder=4)
    for a, b in decision['gate_cone_ids']:
        ax.plot(*to_map([by_id[a]['xy'], by_id[b]['xy']]).T, c=GATE, lw=1.15, alpha=.88, zorder=3)

    accepted = detector_points(row['observations'], cfg['cone_estimation'])
    if not row['input_fresh'] or len(accepted) != decision['accepted_observation_count']:
        raise ValueError(f"Detector input mismatch in {end} at {n}")
    arc_matches = []
    if stage == 0:
        for pt in accepted:
            mapped = to_map(pt)
            survey = turn.match(mapped)
            if survey and survey['uniform_outer_arc']:
                arc_matches.append(survey)
                if survey['source_index'] not in [a['survey']['source_index'] for a in ages]:
                    ax.scatter(*mapped, s=55, marker='x', lw=2, c=NEW, zorder=7)
        selected = [a['survey']['source_index'] for a in ages]
        current = [a for a in ages if a['unseen_s'] == 0]
        in_view = in_rgb(turn.points, [x, y], yaw, turn, cam, rig['rgb'])
        arc_in_frame = {c['source_index'] for j, c in enumerate(turn.cones)
                        if in_view[j] and c['density'] == 'uniform outer arc' and np.linalg.norm(turn.points[j]) < 2.0}
        observed_arc_indices = {a['source_index'] for a in arc_matches}
        if (len(set(selected)) != 6 or not all(a['survey']['uniform_outer_arc'] for a in ages)
                or len(observed_arc_indices) != 2 or observed_arc_indices != arc_in_frame or len(current) != 1
                or observed_arc_indices.intersection(selected) != {current[0]['survey']['source_index']}
                or any(a['survey_center_in_rgb'] != (a['unseen_s'] == 0) for a in ages)):
            raise ValueError(f"Capture {n} no longer matches the six-cone nose comparison")

    back, front, half_width = rear_x - w['rear_overhang_m'], -rear_x + w['front_overhang_m'], w['half_width_m']
    body = to_map([(back, -half_width), (front, -half_width), (front, half_width), (back, half_width)])
    ax.fill(*body.T, fc='#f1f3f3', ec=INK, lw=1.2, zorder=6)
    ax.scatter(*rear, s=15, c=INK, zorder=9)
    arrow(ax, to_map([.045, 0]), to_map([.25, 0]), INK, 1.25)
    sight = cam[:2, 2] / np.linalg.norm(cam[:2, 2])
    arrow(ax, to_map(cam[:2, 3]), to_map(cam[:2, 3] + .48*sight), VIEW)

    if stage == 0:
        caption = f"{decision['candidate_gate_count']} candidate gates · {decision['best_path_update_count']} supported paths"
    elif stage == 1:
        caption = f"First post-nose path · {len(decision['gate_cone_ids'])} gates"
    else:
        caption = f"{len(decision['gate_cone_ids'])} gates on the selected path"
    ax.set_title(f"{end.title()} · Capture {n} · {angle:.1f}°", loc='left', fontsize=12,
                 color=INK, weight='bold', pad=17)
    ax.text(0, 1.0, caption, va='bottom', transform=ax.transAxes, color=MUTED, fontsize=9.3)

    if stage == 2:
        sign = 1 if end == 'east' else -1
        ax.text(-2.8, 1.19*sign, 'Outer row', fontsize=9.2, color=MUTED, va='center')
        ax.text(-2.8, -.18*sign, 'Divider', fontsize=9.2, color=MUTED, va='center')
        ax.plot([-3.83, -3.33], [-1.47]*2, c=INK, lw=2)
        ax.text(-3.58, -1.41, '0.5 m', ha='center', fontsize=8, color=MUTED)
    return dict(sequence=n, rear_xy_m=rear.tolist(), rear_polar_progress_deg=float(angle),
                physical_pan_deg=float(np.degrees(pan[n])), path_mode=decision['path_mode'],
                accepted_observation_count=len(accepted), candidate_gate_count=decision['candidate_gate_count'],
                best_path_update_count=decision['best_path_update_count'], selected_gates=decision['gate_cone_ids'],
                selected_cone_estimates=ages, **(dict(outer_arc_observation_matches=arc_matches) if stage == 0 else {}))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--study', type=Path, default=ROOT / '.local/uturn-lookahead-study')
    parser.add_argument('--output-dir', type=Path, default=DEST)
    args = parser.parse_args()
    archive = course_archive('double-turnaround-j08', 'smooth-outer')
    fig, panels = plt.subplots(2, 3, figsize=(12.7, 9.4), width_ratios=[2.63, 2.57, 5.39])
    fig.subplots_adjust(left=.035, right=.985, bottom=.15, top=.80, hspace=.31, wspace=.12)
    fig.text(.035, .972, 'How six outer cone estimates carried the car around the nose',
             color=INK, fontsize=22, weight='bold', va='top')
    fig.text(.035, .918, 'J08 smooth outer markings  ·  0.5 m lookahead  ·  Each car updated one selected cone estimate and steered using five from earlier images.',
             color=MUTED, fontsize=11)
    evidence = dict(coordinates='Metres from bulb centre, x towards the nose, y left of the inbound axis.',
                    visibility='Geometric image bounds at cone midheight, z = 0.04 m, using calibrated RGB and physical pan. Occlusion is not tested.',
                    matching='Offline nearest cone within 0.10 m, with a runner-up distance gap of at least 0.05 m.',
                    runs={})
    for axs, (end, nose, later) in zip(panels, [('east', 375, 404), ('west', 373, 402)]):
        manifest = read_json(args.study / f'marked-{end}-0.5.json')
        run = ROOT / manifest['run']
        cfg = tomllib.loads(current_profile_bytes((run/'policy_parameters.toml').read_bytes()).decode())
        settings = read_json(run/'setup.json')['settings']
        visit = read_json(run/'verification.json')['visits'][0]
        if (settings['course'] != 'double-turnaround-j08' or settings['cone_layout'] != 'smooth-outer'
                or settings['initial_y_m'] != 0 or settings['adaptive'] or cfg['pursuit']['lookahead_m'] != .5
                or visit['end'] != end or not visit['legal_return']):
            raise ValueError(f"{run} is not the requested successful centered drive")
        with (run/'frames.jsonl').open() as f:
            rows = {r['sequence']: r for r in map(decode_record, f)}
        with (run/'pan-truth.jsonl').open() as f:
            pan = {r['sequence']: r['pan_angle_rad'] for r in map(decode_record, f)}
        turn = TurnMap(archive, end)
        first_gates = next(n for n, r in rows.items() if n > nose and r['policy']['path_mode'] == 'bilateral_delaunay')
        intervals = []
        for mode, frames in groupby(range(340, 451), lambda n: rows[n]['policy']['path_mode']):
            frames = list(frames)
            intervals.append(dict(first_capture=frames[0], last_capture=frames[-1], mode=mode))
        snaps = [decision_panel(ax, turn, end, rows, pan, n, stage, cfg)
                 for stage, (ax, n) in enumerate(zip(axs, (nose, first_gates, later)))]
        evidence['runs'][end] = dict(run=manifest['run'], mode_intervals_340_to_450=intervals, snapshots=snaps)

    for ax, title in zip(panels[0], ['At the geometric nose', 'Delaunay gates resume', 'Farther along the return arm']):
        fig.text(ax.get_position().x0, .865, title, color=PLAN, fontsize=13, weight='bold')
    items = [(MEMORY, 'o', 'white', 'Remembered cone estimate'), (NEW, 'o', NEW, 'Updated cone estimate'),
             (NEW, 'x', 'none', 'Other outer detection'), (SURVEY, '^', SURVEY, 'Surveyed cone')]
    handles = [Line2D([], [], ls='none', marker=m, mec=c, mfc=fc, mew=1.6, markersize=6, label=l) for c,m,fc,l in items]
    handles += [Line2D([], [], c=c, lw=2, ls=ls, label=l) for c,ls,l in
                [(INK,'-','Rear-axle trail'), (PLAN,'--','Planned path'), (GATE,'-','Selected gate'), (VIEW,'-','Camera axis')]]
    fig.legend(handles=handles, loc='lower center', bbox_to_anchor=(.5,.082), ncols=8,
               frameon=False, fontsize=9.1, columnspacing=1.2, handletextpad=.45, handlelength=1.7)
    fig.text(.035, .054, 'Cone estimate labels give seconds since the last update. Lavender shows where cone centers project into the RGB image at the nose.',
             color=MUTED, fontsize=9.6)
    fig.text(.035, .027, 'The black arrow points along the chassis. Angles measure rear-axle travel around the divider. Survey positions were matched offline.',
             color=MUTED, fontsize=9.6)
    args.output_dir.mkdir(exist_ok=True, parents=True)
    fig.savefig(args.output_dir/'cone-memory.png', dpi=175, facecolor='white')
    plt.close(fig)
    (args.output_dir/'cone-memory.json').write_text(json.dumps(evidence, indent=2, allow_nan=False)+'\n')


if __name__ == '__main__':
    main()
