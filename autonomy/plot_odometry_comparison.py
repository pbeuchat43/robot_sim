#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Plot the three odometry modes in the matched circuit-trial CSV."""
import argparse
import csv
from pathlib import Path

from recorded_schema import decode_record, recorded_object

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
import numpy as np

from courses import WIDTH_M
from plot_speed_trial import INK, MUTED, shared_course, style_axes


MODES = {"off": ("Odometry off", "#91572e"),
         "vo": ("Stereo VO", "#246587"),
         "vio": ("Stereo + IMU", "#00766a")}
EVENTS = {"completed_lap": ("o", "Lap complete"), "left_course": ("X", "Contact / departure"),
          "safe_stop": ("s", "Safe stop"), "incomplete": ("^", "Time limit"),
          "clearance_unresolved": ("D", "Clearance unresolved"),
          "verification_failed": ("P", "Verification failed")}
CASES = [("fixed", speed, repeat) for speed in (.5, 1., 1.5, 2., 2.5)
         for repeat in range(1, 3 if speed >= 2. else 2)] + [("adaptive", 2.5, i) for i in (1, 2)]


def read_manifest(path):
    with path.open(newline="") as source:
        rows = [recorded_object(row) for row in csv.DictReader(source)]
    trials = {}
    for row in rows:
        key = (row["odometry"], row["mode"], float(row["target_m_per_s"]), int(row["repeat"]))
        if key in trials or row["outcome"] not in EVENTS:
            raise ValueError(f"Duplicate condition or unknown outcome in {row}")
        row["progress"] = float(row["first_event_progress_m"])
        trials[key] = row
    if set(trials) != {(mode, *case) for mode in MODES for case in CASES}:
        raise ValueError("Expected nine matched conditions for each of off, vo and vio")
    if len({row["run_directory"] for row in rows}) != len(rows):
        raise ValueError("A run was used more than once")
    return trials


def driven_path(row, runs):
    run = runs / row["run_directory"]
    report = decode_record((run / "verification.json").read_text())
    setup = decode_record((run / "setup.json").read_text())["settings"]
    expected = ("circuit", row["odometry"], row["mode"] == "adaptive", float(row["target_m_per_s"]))
    actual = (setup["course"], setup.get("odometry", "vo"), setup["adaptive"], setup["speed_m_per_s"])
    if actual != expected or report["trial_outcome"] != row["outcome"]:
        raise ValueError(f"Manifest differs from the run in {run}")
    samples = report["speed_trial"]["capture_progress"]
    event = report["first_departure"]
    if event:
        samples = [s for s in samples if s["simulation_time_s"] < event["simulation_time_s"]] + [event]
    if abs(samples[-1]["forward_progress_m"] - row["progress"]) > .02:
        raise ValueError(f"First-event progress differs from the manifest in {run}")
    return np.array([(s["x_m"], s["y_m"]) for s in samples])


def marker(ax, x, y, outcome, color, size):
    ax.scatter(x, y, marker=EVENTS[outcome][0], s=size, color=color,
               edgecolors="white", linewidths=.8, zorder=6)


def map_panel(ax, course, row, path, color):
    poses = np.asarray([course.pose(s) for s in np.linspace(0, course.length_m, 600)])
    normal = np.column_stack((-np.sin(poses[:, 2]), np.cos(poses[:, 2])))
    a, b = [poses[:, :2] + sign*WIDTH_M/2*normal for sign in (1, -1)]
    ax.fill(*np.vstack((a, b[::-1])).T, color="#e9eff0", linewidth=0)
    for edge in (a,b):
        ax.plot(*edge.T, color="#b6c3c8", linewidth=.7)
    ax.scatter([p.x for p in course.cones], [p.y for p in course.cones], marker="^",
               color="#82949a", s=6, linewidths=0)
    ax.plot([0, 0], [-WIDTH_M/2, WIDTH_M/2], color=INK, lw=1.3)
    ax.plot(*path.T, color=color, lw=2.5, solid_capstyle="round")
    marker(ax, *path[-1], row["outcome"], color, 74)
    ax.set_xlim(min(a[:,0].min(),b[:,0].min())-.4, max(a[:,0].max(),b[:,0].max())+.4)
    ax.set_ylim(min(a[:,1].min(),b[:,1].min())-.6, max(a[:,1].max(),b[:,1].max())+.45)
    ax.set_aspect("equal")
    ax.set_axis_off()


def comparison(manifest, runs, output):
    trials = read_manifest(manifest)
    displayed_runs = (runs / trials[mode, "adaptive", 2.5, 1]["run_directory"] for mode in MODES)
    course = shared_course(displayed_runs, "circuit")
    fig = plt.figure(figsize=(11.8, 7.3), facecolor="white")
    grid = fig.add_gridspec(2, 3, left=.145, right=.965, top=.80, bottom=.12,
                            wspace=.15, hspace=.34, height_ratios=(.9, 1.45))
    fig.text(.045, .947, "How odometry changes circuit driving", weight="bold", color=INK, fontsize=20)
    fig.text(.045, .90, f"Measured vehicle paths on the {course.length_m:.2f} m simulated circuit"
             "  ·  adaptive 2.5 m/s ceiling, first of two runs", color=MUTED, fontsize=11)
    observed = set()
    for col, (mode, (title, color)) in enumerate(MODES.items()):
        row = trials[mode, "adaptive", 2.5, 1]
        top = fig.add_subplot(grid[0, col])
        top.set_title(title, loc="center", fontsize=13, fontweight="bold", color=color, pad=10)
        map_panel(top, course, row, driven_path(row, runs), color)
        metric = (f'{float(row["lap_time_s"]):.1f} s' if row["outcome"] == "completed_lap"
                  else f'{row["progress"]:.2f} m')
        top.text(.5, -.08, f'{EVENTS[row["outcome"]][1]}  ·  {metric}', transform=top.transAxes,
                 ha="center", va="top", color=INK, fontsize=10)
        ax = fig.add_subplot(grid[1, col])
        style_axes(ax)
        ax.grid(axis="y", visible=False)
        y = np.arange(len(CASES))
        for i, case in enumerate(CASES):
            item = trials[mode, *case]
            progress = item["progress"]
            ax.hlines(i, 0, progress, lw=3, color=color, alpha=.24)
            marker(ax, progress, i, item["outcome"], color, 62)
            observed.add(item["outcome"])
        ax.axvline(course.length_m, color="#a8b5b9", lw=.8, ls="--")
        ax.set_xlim(-.5, course.length_m+1.4)
        ax.set_ylim(len(CASES)-.5, -.5)
        ax.set_xticks([0, 10, 20, round(course.length_m,1)], ["0", "10", "20", f"{course.length_m:.1f}"])
        labels = [f'{mode.title()}  {speed:.1f}' + (f'  ({n})' if (mode == "adaptive" or speed >= 2) else '')
                  for mode, speed, n in CASES]
        ax.set_yticks(y, labels if col == 0 else [])
        ax.tick_params(axis="y", length=0, pad=8)
    fig.text(.045, .495, "First event by controller and speed ceiling (m/s)", color=INK,
             size=12, weight="bold")
    fig.text(.553, .058, "Circuit progress (m)", ha="center", color=MUTED, size=10)
    handles = [Line2D([], [], marker=mark, color=INK, ls="none", ms=6, label=label)
               for outcome, (mark,label) in EVENTS.items() if outcome in observed]
    fig.legend(handles=handles, loc="lower right", bbox_to_anchor=(.966,.468), ncol=len(handles),
               frameon=False, fontsize=9, columnspacing=1, handletextpad=.3)
    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=160)
    plt.close(fig)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("manifest", type=Path, help="canonical 27-run odometry-trials.csv")
    p.add_argument("output", type=Path, help="destination PNG")
    p.add_argument("--runs-root", type=Path, default=Path(__file__).resolve().parents[1]/".local"/"runs")
    args = p.parse_args()
    comparison(args.manifest, args.runs_root, args.output)
