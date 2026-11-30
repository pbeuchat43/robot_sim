# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Plot the actual and replacement outer cone positions in local hairpin coordinates."""
import math
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.lines import Line2D

from variable_s import course_archive

DESTINATION = Path(__file__).resolve().parents[1] / 'docs/uturn-lookahead/outer-markings.png'


def main():
    course = 'double-turnaround-j08'
    archive = course_archive(course, 'missing')
    geometry = archive['geometry']
    baseline = archive['placements']['j08']['cones']
    marked = course_archive(course, 'smooth-outer')['placements']['j08']['cones']
    by_id = {r['source_index']: r for r in baseline}
    new_by_id = {r['source_index']: r for r in marked}
    removed = by_id.keys() - new_by_id.keys()
    added = new_by_id.keys() - by_id.keys()
    unchanged = by_id.keys() & new_by_id.keys()
    radius = geometry['dimensions_m']['outer_bulb_radius']
    fig, panels = plt.subplots(1, 2, figsize=(10.8, 5.75))
    for panel, end in zip(panels, ('east', 'west')):
        center = np.array(geometry['landmarks'][end + '_center'])
        axis = center - geometry['landmarks'][end + '_mouth']
        axis /= np.linalg.norm(axis)
        basis = np.array([axis, [-axis[1], axis[0]]]).T

        def local(pts):
            return (np.array(pts) - center) @ basis

        def selected(records, ids):
            return local([records[i]['xy'] for i in ids])

        for row in geometry['rows']:
            curve = local(row['points'])
            panel.plot(*curve.T, color='#9aaaba', linewidth=1.3, zorder=1)
        fixed = selected(by_id, unchanged)
        old = selected(by_id, removed)
        new = selected(new_by_id, added)
        panel.scatter(*fixed.T, s=30, c='#566979', zorder=2)
        panel.scatter(*old.T, s=90, marker='+', color='#bc4617', linewidth=2.2, zorder=5)
        panel.scatter(*new.T, s=37, marker='o', facecolor='white', edgecolor='#087b77', linewidth=1.7, zorder=4)
        local_old = old[np.linalg.norm(old, axis=1)<2]
        angular_gaps = radius * np.diff(np.sort(np.arctan2(local_old[:,1], local_old[:,0])))
        panel.set_title(f'{end.title()} hairpin', loc='left', fontsize=16, pad=21, weight='semibold')
        panel.text(0, 1.015, f'Original arc gaps   {angular_gaps.min():.2f}–{angular_gaps.max():.2f} m',
                   transform=panel.transAxes, fontsize=10, color='#75472d')
        # The first cone on each approach stays fixed. Mark the larger gap
        # between a fixed cone and its nearest replacement on the arc.
        joins = []
        for sign in (-1, 1):
            old_side = fixed[(abs(fixed[:,1]) > .6) & (fixed[:,0] < 0) & (sign * fixed[:,1] > 0)]
            new_side = new[(np.linalg.norm(new, axis=1)<2) & (sign * new[:,1] > 0)]
            first = new_side[np.argmin(new_side[:,0])]
            near = old_side[np.argmin(np.linalg.norm(old_side-first, axis=1))]
            joins.append((math.dist(first, near), first, near))
        length, first, near = max(joins, key=lambda join:join[0])
        midpoint = .5*(first+near)
        panel.plot(*np.array([first, near]).T, color='#64778a', linestyle=':', linewidth=1.2, zorder=3)
        panel.annotate(f'{length:.2f} m join', midpoint, (-30, -20*np.sign(midpoint[1])),
                       textcoords='offset points', ha='center', va='center', fontsize=9,
                       arrowprops=dict(arrowstyle='-', color='#526478', lw=.8),
                       bbox=dict(fc='white', ec='none', pad=1.2), color='#43505f')
        panel.set_aspect('equal')
        panel.set_xlim(-1.9, 1.6)
        panel.set_ylim(-1.55,1.55)
        panel.set_xticks(np.arange(-1.5, 1.6, .5))
        panel.set_yticks(np.arange(-1.5, 1.6, .5))
        panel.grid(color='#e6eaf0', lw=.7)
        panel.set_axisbelow(True)
        panel.spines[['top','right']].set_visible(False)
        panel.spines[['bottom','left']].set_color('#b1bdc9')
        panel.tick_params(labelsize=9, length=0, color='#526478')
    panels[0].set_ylabel('Lateral position (m)', color='#43505f')
    fig.text(.5, .13, 'Position along the approach axis (m)     •     The arc centre is at (0, 0).', ha='center', fontsize=10)
    fig.suptitle('Outer markings at the two turnaround ends', x=.07, y=.995, ha='left', fontsize=20, weight='semibold')
    handles = [
        Line2D([], [], color='#bc4617', marker='+', markersize=9, mew=2, ls='none', label='Original arc cones'),
        Line2D([], [], color='#087b77', marker='o', mfc='white', mew=1.6, markersize=6, ls='none', label='New arc cones, 0.28 m spacing'),
        Line2D([], [], color='#566979', marker='o', markersize=5, ls='none', label='Unchanged cones'),
        Line2D([], [], color='#9aaaba', lw=1.3, label='Designed boundary'),
    ]
    fig.legend(handles=handles, loc='lower center', bbox_to_anchor=(.5,.035), ncols=4,
               frameon=False, columnspacing=1.5, handletextpad=.55, fontsize=9.5)
    fig.subplots_adjust(left=.07, right=.98, top=.82, bottom=.21, wspace=.10)
    DESTINATION.parent.mkdir(exist_ok=True, parents=True)
    fig.savefig(DESTINATION, dpi=165, bbox_inches='tight', pad_inches=.15)
    plt.close(fig)


if __name__ == '__main__':
    main()
