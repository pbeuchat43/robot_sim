#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Plot the archived shuttle evidence and measured travel through the same return-trunk approach."""
import argparse
from pathlib import Path

from recorded_schema import decode_record

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

from policy_parameters import PARAMS


def trajectory(run):
    poses, times, reused = [], [], []
    with (run/'frames.jsonl').open() as src:
        for row in map(decode_record, src):
            poses.append(row['truth_xy_yaw'])
            times.append(row['simulation_time_s'])
            reused.append(row['policy']['path_mode'] == 'path_continuation')
    poses = np.array(poses)
    xy, yaw = poses[:, :2], poses[:, 2]
    directions = np.column_stack((np.cos(yaw), np.sin(yaw)))
    return xy - .5*PARAMS.vehicle.wheelbase_m*directions, directions, np.array(times), np.array(reused)


def evidence(ax, audit):
    cone_estimates = audit['cone_estimates']
    by_id = {t['cone_id']: np.array(t['xy']) for t in cone_estimates}
    bilateral = audit['candidates'][0]
    for j, (a, b) in enumerate(bilateral['gates']):
        gate = np.array([by_id[a], by_id[b]])
        ax.plot(*gate.T, color='#a5afbc', lw=1., ls='--', label='Rejected gate sequence' if not j else None)
    vertices = np.array(audit['transported_previous_path_xy_m'])
    vertices[0] = [-.5*PARAMS.vehicle.wheelbase_m, 0.]
    ax.plot(*vertices.T, color='#00756b', lw=3, label='Previously accepted path', zorder=3)
    ax.scatter(*vertices[-1], s=46, color='#00756b', zorder=4)
    ax.scatter(*vertices[0], color='#24344e', marker='P', s=60, label='Rear axle', zorder=4)
    for fresh, label in [(True, 'Seen on this capture'), (False, 'Remembered cone')]:
        group = [t for t in cone_estimates if (t['unseen_s'] == 0.) == fresh]
        ax.scatter(*np.array([t['xy'] for t in group]).T, marker='^', s=65, edgecolors='#225cab',
                   facecolors='#447dbe' if fresh else 'white', lw=1.4, label=label, zorder=3)
        for t in group:
            ax.annotate(str(t['cone_id']), t['xy'], xytext=(3, 6), textcoords='offset points', fontsize=8)
    ax.set_aspect('equal')
    ax.set(xlabel='Forward in vehicle frame (m)', ylabel='Left (m)', xlim=(-.86, 1.42), ylim=(-.78, .98),
           title=f"Original fixed-mode stop · capture {audit['stop_sequence']}")
    ax.legend(fontsize=7.7, frameon=False, ncols=2, loc='lower center', bbox_to_anchor=(.48, -.42))


def trace(ax, audit, mode, baseline, candidate):
    xy, direction, _, _ = trajectory(baseline)
    index = audit['stop_sequence']-1
    reference, axis = xy[index], direction[index]
    for run, name, color in [(baseline, 'Baseline', '#676879'), (candidate, 'Continuation enabled', '#00756b')]:
        xy, direction, times, reused = trajectory(run)
        relative = xy-reference
        ahead = relative @ axis
        lateral = relative @ np.array([-axis[1], axis[0]])
        # Align the two cars at the same world cross-section, already on the return arm.
        crossings = np.flatnonzero((ahead[:-1] < -.60) & (ahead[1:] >= -.60) &
                                   (np.abs(lateral[1:]) < .65) & (direction[1:] @ axis > .8))
        if len(crossings) != 1:
            raise ValueError(f'Expected one return crossing in {run}, got {len(crossings)}')
        i = int(crossings[0])
        f = (-.60-ahead[i])/(ahead[i+1]-ahead[i])
        t0 = (1.-f)*times[i] + f*times[i+1]
        distance = np.r_[0., np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
        s0 = (1.-f)*distance[i]+f*distance[i+1]
        window = (times >= t0-.034) & (times <= t0+6.)
        ax.plot(times[window]-t0, distance[window]-s0, color=color, lw=2, label=name)
        reuse = reused & window
        if np.any(reuse):
            ax.scatter(times[reuse]-t0, distance[reuse]-s0, marker='o', s=9, c='#d56a22', zorder=3,
                       label='Using the previous path')
    ax.set(title=f'{mode.capitalize()} controller', xlabel='Time since return-trunk crossing (s)', xlim=(0, 6))
    ax.grid(color='#e3e7eb', lw=.7)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('study', type=Path, help='Directory containing round-trip-{mode}-{arm}.json manifests')
    parser.add_argument('evidence', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    runs = decode_record(args.evidence.read_text())['runs']
    fig, axes = plt.subplots(1, 3, figsize=(12.2, 4.4), gridspec_kw={'width_ratios':[1.22, 1., 1.]})
    evidence(axes[0], next(r for r in runs if not r['adaptive']))
    for ax, mode in zip(axes[1:], ('fixed', 'adaptive')):
        case = next(r for r in runs if r['adaptive'] == (mode == 'adaptive'))
        def recording(arm):
            manifest = decode_record((args.study/f'round-trip-{mode}-{arm}.json').read_text())
            return root/manifest['run']
        trace(ax, case, mode, recording('baseline'), recording('enabled'))
    ymax = max(ax.get_ylim()[1] for ax in axes[1:])
    for ax in axes[1:]:
        ax.set_ylim(-.03, ymax)
    axes[1].set_ylabel('Rear-axle travel (m)')
    handles, labels = axes[1].get_legend_handles_labels()
    axes[1].legend(handles, labels, fontsize=8.1, loc='upper left', bbox_to_anchor=(0., -.21), frameon=False)
    for ax in axes:
        ax.spines[['top', 'right']].set_visible(False)
    fig.suptitle('What the car remembered, and how far it drove', fontsize=16, y=.98)
    fig.subplots_adjust(left=.06, right=.99, wspace=.36, top=.82, bottom=.28)
    fig.savefig(args.output, dpi=155, bbox_inches='tight')
    plt.close(fig)


if __name__ == '__main__':
    main()
