#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Plot the first lap of each matched 0/50 ms pair on the original circuit."""
import argparse
import math
from pathlib import Path

from matplotlib.lines import Line2D
from matplotlib.patches import Patch
from matplotlib.ticker import MaxNLocator

from compare_command_latency import indexed_pairs
from courses import get_course
from evaluate import SurveyProjection
from plot_speed_trial import FIXED, INK, MUTED, plt, read_trial, style_axes


def plot(index, output):
    pairs = indexed_pairs(index, course="circuit")
    if len(pairs) != 4:
        raise ValueError("Expected four completed pairs on the original circuit")
    course = get_course("circuit")
    survey = SurveyProjection(course)
    fig, axes = plt.subplots(4, 1, sharex=True, sharey=True, figsize=(10.2, 8.2))
    fig.subplots_adjust(left=.105, right=.975, top=.815, bottom=.08, hspace=.56)
    fig.suptitle("Lateral tracking with 0 and 50 ms command delay", x=.105, y=.974,
                 ha="left", fontsize=19, weight="bold", color=INK)
    fig.text(.105, .917, f"Original {course.length_m:.2f} m circuit   ·   RealSense D455 stereo VIO   ·   30 Hz camera",
             fontsize=11, color=MUTED)

    baseline = "#155896"
    shade = "#e9eef2"
    styles = [(0, baseline, "-"), (50, FIXED, (0, (4, 2)))]
    conditions = [(1.5, False), (2., False), (2.5, True), (2.5, True)]
    handles = [Line2D([], [], color=color, lw=2.1, ls=line, label=f"{delay} ms") for delay,color,line in styles]
    handles.append(Patch(facecolor=shade, label="Right-hand bend"))
    max_offset = 0.
    departure_seen = False
    for i,(ax, folders,(speed,adaptive)) in enumerate(zip(axes,pairs,conditions)):
        style_axes(ax)
        ax.grid(axis="x", visible=False)
        station = 0.
        for segment in course.segments:
            if segment.curvature < 0.:
                ax.axvspan(station, station+segment.length, color=shade, lw=0., zorder=0)
            station += segment.length
        ax.axhline(0., color="#81919a", lw=.85)
        for folder,(delay,color,line) in zip(folders,styles):
            trial = read_trial(folder, adaptive, course)
            settings = trial.settings
            if (settings["command_delay_ms"], settings["speed_m_per_s"], settings["camera_model"],
                settings["fps"], settings["odometry"]) != (delay, speed, "d455", 30, "vio"):
                raise ValueError(f"{folder}: settings differ from the expected latency comparison")
            # The verifier unwraps the station at the start gate. read_trial clips at the
            # first footprint/cone event and retains its independently replayed substep.
            progress = trial.series[:,5]
            offsets = [100*survey.project(x,y)[1] for x,y in trial.series[:,1:3]]
            max_offset = max(max_offset, max(map(abs, offsets)))
            ax.plot(progress, offsets, color=color, ls=line, lw=1.5)
            if trial.departure:
                departure_seen = True
                ax.scatter(progress[-1],offsets[-1], marker="X", color=color, s=52,
                           edgecolor="white", linewidth=.7, zorder=4)
        title = f"Adaptive up to {speed:.1f} m/s  ·  repeat {i-1}" if adaptive else f"Fixed speed  ·  {speed:.1f} m/s"
        ax.set_title(title, loc="left", pad=5, fontsize=11, color=INK, weight="bold")
    if departure_seen:
        handles.append(Line2D([],[],marker="X",ls="none",color=INK,label="First contact or lane exit"))
    fig.legend(handles=handles, loc="upper left", bbox_to_anchor=(.098,.896), ncol=len(handles),
               frameon=False, fontsize=10, handlelength=2.4, columnspacing=2.1)
    limit = max(5, 5*math.ceil(max_offset/5))
    axes[0].set_ylim(-limit*1.06, limit*1.06)
    axes[0].yaxis.set_major_locator(MaxNLocator(nbins=4, integer=True, symmetric=True, steps=[1, 2, 5, 10]))
    axes[-1].set_xlim(0, course.length_m+.05)
    axes[-1].set_xticks([0, 5, 10, 15, 20, 25, 30])
    axes[-1].set_xlabel("Distance along the surveyed centerline (m)", fontsize=11, color=INK)
    fig.supylabel("Signed centerline offset (cm)   ·   positive to the left", x=.02,
                  y=.448, fontsize=11, color=INK)
    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=180, facecolor="white")
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("index", type=Path, help="path to the run_command_latency_trials.py index")
    parser.add_argument("output", type=Path, help="destination figure path")
    args = parser.parse_args()
    plot(args.index, args.output)
