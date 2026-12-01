#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Plot the actual first lap or first departure for each camera on one closed course."""
import argparse
from pathlib import Path

from recorded_schema import decode_record

from matplotlib.lines import Line2D
from plot_speed_trial import ADAPTIVE, CONE_BLUE, INK, MUTED, plt, read_trial, shared_course, cone_estimate_map

CAMERA_TITLES = {
    "d455": "RealSense D455",
    "oak-d-pro-ff": "OAK-D Pro FF",
    "oak-d-pro-ff-97": "OAK-D Pro FF-97",
    "zed-2i": "ZED 2i",
}


def plot(index, name, output):
    entries = [row for row in decode_record(index.read_text()) if row["course"] == name]
    if len(entries) != 4 or {r["camera"] for r in entries} != set(CAMERA_TITLES):
        raise ValueError("The index must contain one completed recording per physical camera on this course")
    course = shared_course((index.parent / entry["run"] for entry in entries), name)
    if not course.closed:
        raise ValueError("Choose a closed course")
    fig, axes = plt.subplots(2, 2, figsize=(10.6, 9.3), sharex=True, sharey=True)
    fig.subplots_adjust(left=.08, right=.98, top=.84, bottom=.095, wspace=.12, hspace=.26)
    title = {"circuit": "Original circuit", "technical": "Technical circuit",
             "technical-scaled": "Expanded technical circuit"}.get(name, name.capitalize())
    fig.suptitle(f"{title} · four camera drives", x=.08, y=.974,
                 ha="left", color=INK, fontsize=20, weight="bold")
    cap = None
    departures = stops = False
    for ax, entry in zip(axes.flat, entries):
        folder = index.parent / entry["run"]
        trial = read_trial(folder, True, course)
        cruise = trial.settings["speed_m_per_s"]
        if cap is not None and cap != cruise:
            raise ValueError("Speed ceilings differ between runs")
        cap = cruise
        cone_estimate_map(ax, course, [(trial, ADAPTIVE, "-")])
        end_time, _, _, _, _, progress = trial.series[-1]
        departures |= trial.departure
        if trial.event == "Stopped before finish":
            stops = True
            last_motion = next((i for i in range(len(trial.series)-1, -1, -1)
                                if trial.series[i, 3] >= .005), -1)
            end_time, x, y, _, _, progress = trial.series[min(last_motion + 1, len(trial.series)-1)]
            ax.scatter(x, y, marker="s", color=ADAPTIVE, edgecolor="white", linewidth=1, s=52, zorder=5)
        ax.set_title(CAMERA_TITLES[entry["camera"]], loc="left", fontsize=12, color=INK, weight="bold", pad=17)
        ax.text(0, 1.008, f"{trial.event}  ·  {progress:.1f} m  ·  {end_time:.1f} s",
                transform=ax.transAxes, fontsize=9, color=MUTED)
    fig.text(.08, .913, f"{course.length_m:.1f} m lap   /   1.20 m lane   /   "
             f"adaptive pursuit up to {cap:.1f} m/s   /   stereo VIO", fontsize=11, color=MUTED)
    handles = [
        Line2D([], [], marker="^", linestyle="none", color=CONE_BLUE, label="Surveyed cone"),
        Line2D([], [], color=ADAPTIVE, linewidth=2.4, label="Vehicle trajectory"),
    ]
    if departures:
        handles.append(Line2D([], [], marker="X", linestyle="none", color=ADAPTIVE, label="First contact or lane departure"))
    if stops:
        handles.append(Line2D([], [], marker="s", linestyle="none", color=ADAPTIVE, label="Stopped before finish"))
    fig.legend(handles=handles, loc="lower center", bbox_to_anchor=(.5, .004), ncol=len(handles), frameon=False)
    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=145, facecolor="white")
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("index", type=Path)
    parser.add_argument("course")
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    plot(args.index, args.course, args.output)
