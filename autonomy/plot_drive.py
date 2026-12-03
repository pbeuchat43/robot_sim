#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Plot a recorded closed-loop run, its stereo trajectory and one camera/controller decision."""
import argparse
import math
from pathlib import Path
import sys

from recorded_schema import decode_record

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from matplotlib.patches import Rectangle
from matplotlib.transforms import offset_copy
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "perception"))
from classroom_handover import COURSE_NAME as HANDOVER
from cone_track import CONES, RADIUS_M
from variable_s import DESIGN_COURSES, DRIVE_COURSES, SHUTTLE, SPLIT_REJOIN, course_archive, fixtures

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


def world_panel(ax, rows, frame, course_name="bend", title="World trajectory", *, mirror=False, cone_layout="authored"):
    truth = np.array([r["truth_xy_yaw"][:2] for r in rows])
    odometry_mode = rows[0].get("odometry_mode", "vo")
    metric_axes(ax, "World X (m)", "World Y (m)")
    ax.set_title(title, loc="left", weight="bold", pad=17)
    course = None
    wall_lines = None
    if course_name in DESIGN_COURSES:
        marker_size = 9
        split = course_name in SPLIT_REJOIN
        survey = course_archive(course_name, cone_layout)
        placement = survey["placements"][course_name.split("-")[-1]]
        orient = np.array([1, -1 if mirror else 1])
        paths = survey["geometry"]["paths"]
        path_names = ("upper", "lower") if split else ("shuttle",) if course_name in SHUTTLE else ("remembered",)
        centerlines = [np.asarray(paths[k]) * orient for k in path_names]
        reference_label = "Reference lane paths" if split else "Reference centerline"
        # Entry and exit are different physical rows. Joining them would draw
        # an imaginary right boundary through the entire one-sided stretch.
        boundaries = []
        for row in survey["geometry"]["rows"]:
            cones = [c for c in placement["cones"] if c["row"] == row["name"]]
            boundaries.append(np.asarray([c["xy"] for c in sorted(cones,key=lambda c:c["station_m"])]) * orient)
        if course_name in fixtures.COURSES or "wall_cones" in placement:
            from stress_series.shuttle import surveyed_walls
            walls = placement.get("wall_cones",placement["cones"])
            # Original split plots and their scorer connect the archived displaced cones directly.
            geom = None if split and course_name in fixtures.ORIGINAL_COURSES else survey["geometry"]
            fitted = surveyed_walls(walls, geom)
            wall_lines = [fitted[row["name"]] * orient for row in survey["geometry"]["rows"]]
    else:
        if course_name == "bend":
            marker_size = 29
            from courses import legacy_missing_cones
            removed = set(legacy_missing_cones("bend")) if cone_layout=="missing" else set()
            cones = [c for c in CONES if c.id not in removed]
            angles = np.array([math.atan2(c.x, RADIUS_M-c.y) for c in cones])
            angles = np.linspace(angles.min(), angles.max(), 160)
            center = np.column_stack([RADIUS_M*np.sin(angles), RADIUS_M*(1-np.cos(angles))])
            offset = RADIUS_M - math.hypot(truth[0,0], truth[0,1]-RADIUS_M)
        else:
            from courses import get_course
            marker_size = 20
            course = get_course(course_name, cone_layout)
            cones,center = course.cones,np.asarray(course.centerline)
        boundaries = [np.array([(c.x,c.y) for c in cones if c.side==side]) for side in dict.fromkeys(c.side for c in cones)]
        centerlines = [center]
        reference_label = "Surveyed centerline"
    for i,pts in enumerate(boundaries):
        boundary = np.vstack((pts,pts[0])) if course and course.closed else pts
        if course_name != HANDOVER:
            line = wall_lines[i] if wall_lines is not None else boundary
            ax.plot(*line.T, color=BLUE, alpha=.30, lw=.9)
        ax.scatter(*pts.T, marker="^", s=marker_size, color=BLUE, linewidths=0,
                   label="Surveyed cones" if i==0 else None)
    for i, center in enumerate(centerlines):
        ax.plot(*center.T, ls=":", lw=1.8, color="#81949d", label=reference_label if i == 0 else None)
    if course:
        x, y, angle = course.pose(course.completion_station_m)
        half_width = course.sample(course.completion_station_m)[3]/2 if course_name == HANDOVER else .60
        normal = np.array([-math.sin(angle), math.cos(angle)])*half_width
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
        label_offset = (-48,-24) if course_name in DESIGN_COURSES else (4,-25)
        ax.annotate(f"Frame {rows[frame]['sequence']}", marker, xytext=label_offset,
                    textcoords="offset points", color=INK, weight="bold", fontsize=9,
                    arrowprops=dict(arrowstyle="-", color=INK))
    if course_name == "bend":
        ax.annotate(f"Start\n{offset:+.2f} m from center", truth[0], xytext=(6,28),
                    textcoords="offset points", fontsize=9, color=INK,
                    arrowprops=dict(arrowstyle="-", color=MUTED))
    ax.margins(x=.09, y=.15)
    if course_name != "bend":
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
    cone_estimates = {t["cone_id"]: np.asarray(t["xy"]) for t in decision["cone_estimates"]}
    gates = [(cone_estimates[a], cone_estimates[b]) for a,b in decision["gate_cone_ids"]]
    path = np.asarray(decision["path"])
    inferred = decision.get("path_mode") == "single_boundary"
    target = decision["target"]
    metric_axes(ax, "Forward in vehicle frame (m)", "Left (m)")
    ax.set_title("Controller decision", loc="left", weight="bold", pad=12)
    if gates:
        ax.add_collection(LineCollection(gates, colors="#899aab", linewidths=1.3,
                                         linestyles="--", label="Selected gates"))
    if cone_estimates:
        ax.scatter(*np.array(list(cone_estimates.values())).T, marker="^", s=28, color=BLUE,
                   linewidths=0, zorder=3, label="Cone estimates")
    if len(path):
        ax.plot(*path.T, color=ORANGE if inferred else TEAL, ls=":" if inferred else "-",
                marker=".", markersize=5, lw=2.2, label="Inferred center path" if inferred else "Midpoint path")
    boundary = [cone_estimates[k] for k in decision["boundary_cone_ids"]] if inferred else []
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
    selected = [p for edge in gates for p in edge] + list(path) + boundary
    if not selected:
        selected = list(cone_estimates.values()) or [(1.,0.)]
    xy = np.asarray(selected)
    ax.set_xlim(min(-.53, xy[:,0].min()-.18), max(2.3, xy[:,0].max()+.35))
    ax.set_ylim(min(-.94, xy[:,1].min()-.2), max(.94, xy[:,1].max()+.2))
    handles, labels = ax.get_legend_handles_labels()
    if handles:
        ax.legend(handles, labels, loc="upper center", bbox_to_anchor=(.5,-.24), ncol=4,
                  frameon=False, fontsize=8, handlelength=1.3, columnspacing=1.05)


def recorded_course(run):
    if (run/"verification.json").is_file():
        report = decode_record((run/"verification.json").read_text())
        if "course" in report:
            return report["course"]
    if (run/"setup.json").is_file():
        return decode_record((run/"setup.json").read_text()).get("settings", {}).get("course", "bend")
    return "bend"


def plot(run, output, sequence=None, course_name=None):
    course_name = course_name or recorded_course(run)
    settings = decode_record((run/"setup.json").read_text())["settings"] if (run/"setup.json").is_file() else {}
    mirror = course_name in SPLIT_REJOIN and settings.get("mirror_course",False)
    cone_layout = settings.get("cone_layout","authored")
    with (run / "frames.jsonl").open() as stream:
        rows = [decode_record(line) for line in stream if line.strip()]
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
    title = {HANDOVER: f"Classroom boundary handover · {cone_layout} placement",
             "bend":"Closed-loop cone following", "s-bend":"Closed-loop S-bend", "circuit":"Closed-loop circuit",
             "technical":"Closed-loop technical circuit", "technical-scaled":"Closed-loop scaled technical circuit",
             "variable-s-clean":"Variable-width S-course · clean placement",
             "variable-s-regular":"Variable-width S-course · regular placement",
             "split-rejoin-clean":"Split and rejoin · clean placement",
             "split-rejoin-regular":"Split and rejoin · regular placement"}
    if course_name in fixtures.ALL_COURSES:
        kind, variant = fixtures.ALL_COURSES[course_name]
        family = {"s":"Variable-width S-bend", "split":"Split and rejoin", "shuttle":"Double turnaround"}[kind]
        setting = (f"{fixtures.TARGET[variant]:g} m missing-gap target" if variant in fixtures.TARGET
                   else f"±{round(100*fixtures.JITTER[variant])} cm cone scatter" if variant in fixtures.JITTER
                   else f"{variant} placement")
        title[course_name] = family + " · " + setting
    fig.suptitle(title[course_name] + (" · mirrored" if mirror else ""), x=.068, y=.971, ha="left",
                 color=INK, fontsize=23, fontweight="bold")
    t = rows[-1]["simulation_time_s"]-rows[0]["simulation_time_s"]
    fig.text(.068,.904, f"{len(rows)} stereo captures over {t:.1f} simulated seconds.  "
             "The world survey and simulated pose are used for evaluation only.",
             fontsize=10.5, color=MUTED)
    world_panel(fig.add_subplot(grid[:,0]), rows, i, course_name, mirror=mirror, cone_layout=cone_layout)
    camera = fig.add_subplot(grid[0,1])
    camera.imshow(plt.imread(images[sequence]))
    camera.set_axis_off()
    camera_label = "RGB camera" if images[sequence].stem.startswith("rgb-") else "Left camera"
    camera.set_title(f"{camera_label}  ·  Frame {sequence}  ·  {row['simulation_time_s']:.2f} s",
                     loc="left", weight="bold", pad=10)
    local_panel(fig.add_subplot(grid[1,1]), row)
    steering = math.degrees(row["command"]["steering_rad"])
    speed = row["command"]["speed_m_per_s"]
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
    parser.add_argument("--course", choices=DRIVE_COURSES, help="defaults to the run's recorded course")
    parser.add_argument("--frame", type=int, help="choose a saved camera sequence (default: nearest midpoint)")
    args = parser.parse_args()
    plt.rcParams.update({"font.family":"DejaVu Sans", "axes.labelcolor":MUTED,
                         "text.color":INK, "axes.titlesize":14, "axes.labelsize":10})
    plot(args.run, args.output, args.frame, args.course)
