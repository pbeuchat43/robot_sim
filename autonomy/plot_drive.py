#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Plot a recorded closed-loop run, its stereo trajectory and one camera/controller decision."""
import argparse
import json
import math
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from matplotlib.patches import Rectangle
from matplotlib.transforms import offset_copy
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "perception"))
from cone_track import CONES, RADIUS_M
from courses import COURSE_NAMES

INK, MUTED = "#202e38", "#50636e"
BLUE, TEAL, ORANGE = "#325d9f", "#08766f", "#b34d16"


def vo_trajectory(rows):
    """Integrate only recorded valid relative VO. Align once to the simulator start for display."""
    x, y, yaw = rows[0]["truth_xy_yaw"]
    poses = []
    for row in rows:
        if row["vo"]["valid"]:
            dx, dy, dyaw = row["vo"]["delta"]
            x, y = x + math.cos(yaw)*dx - math.sin(yaw)*dy, y + math.sin(yaw)*dx + math.cos(yaw)*dy
            yaw += dyaw
        poses.append((x, y))
    return np.array(poses)


def metric_axes(ax, x_label, y_label):
    ax.set_facecolor("#f6f8f8")
    ax.set_aspect("equal", adjustable="box")
    ax.set_axisbelow(True)
    ax.grid(color="#dce3e4", linewidth=.75)
    ax.tick_params(colors=MUTED, length=3)
    ax.set_xlabel(x_label)
    ax.set_ylabel(y_label)
    for spine in ax.spines.values():
        spine.set_color("#cbd5d8")


def world_panel(ax, rows, frame, course_name="bend", title="World trajectory"):
    truth = np.array([r["truth_xy_yaw"][:2] for r in rows])
    odometry_mode = rows[0].get("odometry_mode", "vo")
    metric_axes(ax, "World X (m)", "World Y (m)")
    ax.set_title(title, loc="left", weight="bold", pad=17)
    if course_name == "bend":
        cones = CONES
        angles = np.array([math.atan2(c.x, RADIUS_M-c.y) for c in cones])
        angles = np.linspace(angles.min(), angles.max(), 160)
        center = np.column_stack([RADIUS_M*np.sin(angles), RADIUS_M*(1-np.cos(angles))])
        offset = RADIUS_M - math.hypot(truth[0,0], truth[0,1]-RADIUS_M)
        course = None
    else:
        from courses import get_course
        from evaluate import SurveyProjection
        course = get_course(course_name)
        cones, center = course.cones, np.asarray(course.centerline)
        _, offset = SurveyProjection(course).project(*truth[0])
    for side in ("left", "right"):
        pts = np.array([(c.x, c.y) for c in cones if c.side == side])
        boundary = np.vstack((pts,pts[0])) if course and course.closed else pts
        ax.plot(*boundary.T, color=BLUE, alpha=.30, lw=.9)
        ax.scatter(*pts.T, marker="^", s=20 if course else 29, color=BLUE, linewidths=0,
                   label="Surveyed cones" if side == "left" else None)
    ax.plot(*center.T, ls=":", lw=1.8, color="#81949d", label="Surveyed centerline")
    if course:
        x, y, angle = course.pose(course.completion_station_m)
        normal = np.array([-math.sin(angle), math.cos(angle)])*.60
        ends = np.array([[x,y]-normal, [x,y]+normal])
        ax.plot(*ends.T, color=INK, lw=1.2, ls=(0,(2,2)), zorder=3,
                label="Start / finish line" if course.closed else "Finish line")
    ax.plot(*truth.T, lw=4.1, color=TEAL, label="Simulated trajectory", solid_capstyle="round")
    if odometry_mode != "off":
        ax.plot(*vo_trajectory(rows).T, lw=2.0, ls=(0,(4.,3.)), color=ORANGE,
                label="Stereo VIO" if odometry_mode == "vio" else "Stereo VO")
    ax.scatter(*truth[0], s=48, facecolor="white", edgecolor=INK, lw=1.4, zorder=4)
    ax.scatter(*truth[-1], s=29, marker="s", color=TEAL, zorder=4)
    if frame is not None:
        marker = rows[frame]["truth_xy_yaw"][:2]
        ax.scatter(*marker, s=57, facecolor="white", edgecolor=INK, lw=1.5, zorder=5)
        ax.annotate(f"Frame {rows[frame]['sequence']}", marker, xytext=(4,-25),
                    textcoords="offset points", color=INK, weight="bold", fontsize=9,
                    arrowprops=dict(arrowstyle="-", color=INK))
    if not course:
        ax.annotate(f"Start\n{offset:+.2f} m from center", truth[0], xytext=(6,28),
                    textcoords="offset points", fontsize=9, color=INK,
                    arrowprops=dict(arrowstyle="-", color=MUTED))
    ax.margins(x=.09, y=.15)
    if course:
        ax.legend(loc="upper center", bbox_to_anchor=(.5,0),
                  bbox_transform=offset_copy(ax.transAxes, fig=ax.figure, y=-39, units="points"),
                  ncol=3, frameon=False,
                  fontsize=8, handlelength=1.5, columnspacing=1., borderpad=.3)
    else:
        ax.legend(loc="upper left", ncol=1, frameon=True, facecolor="white",
                  edgecolor="#dce3e4", fontsize=9, framealpha=.95, borderpad=.7)


def local_panel(ax, row):
    decision = row["policy"]
    command = row["command"]
    tracks = {t["id"]: np.asarray(t["xy"]) for t in decision["tracks"]}
    gates = [(tracks[a], tracks[b]) for a,b in decision["gate_track_ids"]]
    path = np.asarray(decision["path"])
    inferred = decision.get("path_mode") == "single_boundary"
    target = decision["target"]
    metric_axes(ax, "Forward in vehicle frame (m)", "Left (m)")
    ax.set_title("Controller decision", loc="left", weight="bold", pad=12)
    if gates:
        ax.add_collection(LineCollection(gates, colors="#899aab", linewidths=1.3,
                                         linestyles="--", label="Selected gates"))
    if tracks:
        ax.scatter(*np.array(list(tracks.values())).T, marker="^", s=28, color=BLUE,
                   linewidths=0, zorder=3, label="Tracked cones")
    if len(path):
        ax.plot(*path.T, color=ORANGE if inferred else TEAL, ls=":" if inferred else "-",
                marker=".", markersize=5, lw=2.2, label="Inferred center path" if inferred else "Midpoint path")
    if inferred:
        boundary = [tracks[k] for k in decision["boundary_track_ids"]]
        if boundary:
            ax.plot(*np.asarray(boundary).T, color=BLUE, lw=1.2, label="Observed boundary")
    if target is not None:
        ax.scatter(*target, color=ORANGE, marker="D", s=43, zorder=4, label="Pursuit target")
    # A scale footprint and the commanded front-wheel direction.
    ax.add_patch(Rectangle((-.28,-.145), .56,.29, facecolor="#d4dadc", edgecolor=INK, zorder=3))
    angle = command["steering_rad"]
    ax.arrow(.16, 0, .35*math.cos(angle), .35*math.sin(angle), width=.019, color=INK,
             length_includes_head=True, head_width=.10, zorder=4)
    # Show the complete selected route and both sides of each selected gate.
    selected = [p for edge in gates for p in edge] + list(path)
    if not selected:
        selected = list(tracks.values()) or [(1.,0.)]
    xy = np.asarray(selected)
    ax.set_xlim(min(-.53, xy[:,0].min()-.18), max(2.3, xy[:,0].max()+.35))
    ax.set_ylim(min(-.94, xy[:,1].min()-.2), max(.94, xy[:,1].max()+.2))
    handles, labels = ax.get_legend_handles_labels()
    if handles:
        ax.legend(handles, labels, loc="upper center", bbox_to_anchor=(.5,-.24), ncol=4,
                  frameon=False, fontsize=8, handlelength=1.3, columnspacing=1.05)


def recorded_course(run):
    if (run/"verification.json").is_file():
        report = json.loads((run/"verification.json").read_text())
        if "course" in report:
            return report["course"]
    if (run/"setup.json").is_file():
        return json.loads((run/"setup.json").read_text()).get("settings", {}).get("course", "bend")
    return "bend"


def plot(run, output, sequence=None, course_name=None):
    course_name = course_name or recorded_course(run)
    with (run / "frames.jsonl").open() as stream:
        rows = [json.loads(line) for line in stream if line.strip()]
    if not rows:
        raise ValueError("empty frames.jsonl")
    frames = {r["sequence"]:i for i,r in enumerate(rows)}
    images = {int(p.stem.split("-")[-1]):p for pattern in ("left-*.png","rgb-*.png") for p in run.glob(pattern)}
    available = sorted(images.keys() & frames.keys())
    if not available:
        raise ValueError("no recorded camera PNG matches a sequence in frames.jsonl")
    if sequence is None:
        sequence = min(available, key=lambda n: abs(frames[n] - (len(rows)-1)/2))
    if sequence not in available:
        raise ValueError(f"no matching saved image for frame {sequence}; available: {available}")
    i = frames[sequence]
    row = rows[i]
    fig = plt.figure(figsize=(13,7.65), facecolor="white")
    fig.subplots_adjust(left=.068, right=.968, bottom=.135, top=.828, wspace=.18, hspace=.46)
    grid = fig.add_gridspec(2,2,width_ratios=(1.15,1),height_ratios=(1.18,1))
    title = {"bend":"Closed-loop cone following", "s-bend":"Closed-loop S-bend", "circuit":"Closed-loop circuit",
             "technical":"Closed-loop technical circuit", "technical-scaled":"Closed-loop scaled technical circuit"}
    fig.suptitle(title[course_name], x=.068, y=.971, ha="left",
                 color=INK, fontsize=23, fontweight="bold")
    t = rows[-1]["simulation_time_s"]-rows[0]["simulation_time_s"]
    fig.text(.068,.904, f"{len(rows)} stereo captures over {t:.1f} simulated seconds.  "
             "The world survey and simulated pose are used for evaluation only.",
             fontsize=10.5, color=MUTED)
    world_panel(fig.add_subplot(grid[:,0]), rows, i, course_name)
    camera = fig.add_subplot(grid[0,1])
    camera.imshow(plt.imread(images[sequence]))
    camera.set_axis_off()
    camera_label = "RGB camera" if images[sequence].stem.startswith("rgb-") else "Left camera"
    camera.set_title(f"{camera_label}  ·  Frame {sequence}  ·  {row['simulation_time_s']:.2f} s",
                     loc="left", weight="bold", pad=10)
    local_panel(fig.add_subplot(grid[1,1]), row)
    steering = math.degrees(row["command"]["steering_rad"])
    speed = row["command"]["speed_m_s"]
    caption = ("Odometry disabled for this run." if row.get("odometry_mode") == "off" else
               "Odometry is aligned to the initial simulated pose once.")
    fig.text(.068,.065,caption, fontsize=9, color=MUTED)
    fig.text(.968,.028,f"Frame {sequence} command   {speed:.2f} m/s   ·   Steering {steering:+.1f}° (left positive)",
             ha="right", fontsize=9.5, color=INK)
    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=160)
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path, help="directory containing frames.jsonl and saved left camera frames")
    parser.add_argument("output", type=Path, help="destination PNG")
    parser.add_argument("--course", choices=COURSE_NAMES, help="defaults to the run's recorded course")
    parser.add_argument("--frame", type=int, help="choose a saved camera sequence (default: nearest midpoint)")
    args = parser.parse_args()
    plt.rcParams.update({"font.family":"DejaVu Sans", "axes.labelcolor":MUTED,
                         "text.color":INK, "axes.titlesize":14, "axes.labelsize":10})
    plot(args.run, args.output, args.frame, args.course)
