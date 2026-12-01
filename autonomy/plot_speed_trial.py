#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Compare two circuit trials at one speed ceiling, ending each trace at its first scored event."""
import argparse
from dataclasses import dataclass
import math
from pathlib import Path

from recorded_schema import decode_record

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
import numpy as np

from courses import WIDTH_M, get_course

INK = "#23343e"
MUTED = "#536773"
FIXED = "#b54b1b"
ADAPTIVE = "#00746c"
CONE_BLUE = "#416b9d"


@dataclass
class Trial:
    label: str
    settings: dict
    series: np.ndarray  # time, world x, world y, realized speed, selected lookahead, forward station
    event: str
    departure: bool


def shared_course(runs, expected_name=None):
    """Select the physical cone map shared by the displayed trajectories."""
    maps = set()
    for run in runs:
        settings = decode_record((run / "setup.json").read_text())["settings"]
        maps.add((settings["course"], settings.get("cone_layout", "authored")))
    if len(maps) != 1:
        raise ValueError(f"Trajectories require one course and cone layout, found {sorted(maps)}")
    name, layout = maps.pop()
    if expected_name is not None and name != expected_name:
        raise ValueError(f"Expected recorded course {expected_name!r}, found {name!r}")
    return get_course(name, layout)


def read_trial(run, adaptive, course):
    settings = decode_record((run / "setup.json").read_text())["settings"]
    if settings["course"] != course.name or settings["adaptive"] != adaptive:
        raise ValueError(f"Expected {'adaptive' if adaptive else 'fixed'} circuit settings in {run}")
    report = decode_record((run / "verification.json").read_text())
    trial = report["speed_trial"]
    if trial["adaptive"] != adaptive or trial["configured_speed_m_per_s"] != settings["speed_m_per_s"]:
        raise ValueError(f"Scored controller mode or speed differs from setup in {run}")
    samples = trial["capture_progress"]
    if not samples:
        raise ValueError(f"No scored trajectory in {run}")
    event = report["first_departure"]
    if event is not None:
        # Preserve the independent verifier's substep position and event speed.
        samples = [s for s in samples if s["simulation_time_s"] < event["simulation_time_s"]] + [event]
        desc = {"footprint_boundary":"Lane departure", "cone_flange":"Cone contact",
                "both":"Lane departure and cone contact"}[event["kind"]]
    elif trial["lap_completed"]:
        desc = "Lap completed" if report["trial_outcome"] == "completed_lap" else "Finish crossed"
    else:
        desc = {"safe_stop":"Stopped before finish", "clearance_unresolved":"Clearance unresolved",
                "verification_failed":"Verification failed"}.get(report["trial_outcome"], "Run ended before finish")

    lookahead = {}
    with (run / "frames.jsonl").open() as source:
        for line in source:
            row = decode_record(line)
            policy = row["policy"]
            lookahead[row["sequence"]] = policy["lookahead_m"] if policy["target"] is not None else math.nan
            if row["sequence"] >= samples[-1]["sequence"]:
                break
    series = []
    for sample in samples:
        # A substep or interpolated finish is driven by the preceding capture.
        sequence = sample["sequence"] - int(sample["sample"] != "capture")
        series.append((sample["simulation_time_s"], sample["x_m"], sample["y_m"],
                       sample["speed_m_per_s"], lookahead[sequence], sample["forward_progress_m"]))
    data = np.asarray(series)
    data[:,0] -= data[0,0]
    return Trial("Adaptive" if adaptive else "Fixed", settings, data, desc, event is not None)


def style_axes(ax):
    ax.set_axisbelow(True)
    ax.grid(True, color="#dfe5e6", lw=.65)
    ax.tick_params(color="#a5b2b7", labelcolor=MUTED, labelsize=9, length=3)
    for spine in ax.spines.values():
        spine.set_color("#c4cfd3")
    ax.spines[["right","top"]].set_visible(False)


def cone_estimate_map(ax, course, trials):
    style_axes(ax)
    ax.set_title("Circuit trajectories", loc="left", weight="bold", pad=10)
    # Dense offset curves render the survey ribbon. Actual cone locations are separate.
    a = np.linspace(0,course.length_m,500)
    poses = np.asarray([course.pose(s) for s in a])
    center = poses[:,:2]
    left = np.column_stack((-np.sin(poses[:,2]),np.cos(poses[:,2])))
    edges = [center + sign*WIDTH_M/2*left for sign in (-1,1)]
    from matplotlib.collections import PolyCollection
    ribbons = np.stack((edges[0][:-1], edges[0][1:], edges[1][1:], edges[1][:-1]), axis=1)
    ax.add_collection(PolyCollection(ribbons, facecolors="#eaf0f1", edgecolors="none", antialiased=False))
    for edge in edges:
        ax.plot(*edge.T, color="#b4c2c6", lw=.7)
    ax.scatter([p.x for p in course.cones],[p.y for p in course.cones], marker="^", s=15,
               color=CONE_BLUE, linewidths=0, zorder=3)
    ax.plot([0,0],[-WIDTH_M*.59,WIDTH_M*.59], color=INK, lw=1.3, zorder=4)
    ax.annotate("Start / finish",(0,-WIDTH_M/2),xytext=(3,-17),textcoords="offset points",fontsize=8,color=MUTED)
    for trial,color,linestyle in reversed(trials):
        data=trial.series
        ax.plot(data[:,1],data[:,2],ls=linestyle,color=color,lw=2.2,solid_capstyle="round",zorder=4)
        if trial.departure:
            ax.scatter(data[-1,1],data[-1,2],s=105,marker="X",color=color,edgecolors="white",linewidths=1.1,zorder=5)
    ax.set_aspect("equal", adjustable="box")
    ax.set_xlabel("World X (m)")
    ax.set_ylabel("World Y (m)")
    ax.margins(x=.065,y=.13)


def compare(fixed_run, adaptive_run, output):
    course = shared_course((fixed_run, adaptive_run))
    if not course.closed:
        raise ValueError("A closed course is required for a lap comparison")
    fixed = read_trial(fixed_run, False, course)
    adaptive = read_trial(adaptive_run, True, course)
    for field in ("speed_m_per_s","fps","plant","initial_y_m","initial_yaw_deg"):
        if adaptive.settings[field] != fixed.settings[field]:
            raise ValueError(f"Trial settings differ in {field}")
    trials = [(fixed,FIXED,(0,(4.,2.))), (adaptive,ADAPTIVE,"-")]
    fig = plt.figure(figsize=(11.8,6.5), facecolor="white")
    fig.subplots_adjust(left=.07,right=.975,top=.78,bottom=.19,wspace=.24,hspace=.39)
    grid = fig.add_gridspec(2,2,width_ratios=(1.13,1))
    map_ax = fig.add_subplot(grid[:,0])
    speed_ax = fig.add_subplot(grid[0,1])
    look_ax = fig.add_subplot(grid[1,1],sharex=speed_ax)
    cap = fixed.settings["speed_m_per_s"]
    fig.text(.07,.935,f"Fixed and adaptive control at a {cap:g} m/s ceiling",weight="bold",fontsize=19.5,color=INK)
    fig.text(.07,.878,f"{course.length_m:.2f} m circuit   ·   {fixed.settings['fps']:g} Hz controller   ·   "
             "Paths and speeds measured in simulation",fontsize=10,color=MUTED)
    cone_estimate_map(map_ax,course,trials)
    for ax,title,unit in ((speed_ax,"Realized vehicle speed","Speed (m/s)"),
                          (look_ax,"Pursuit lookahead","Lookahead (m)")):
        style_axes(ax)
        ax.set_title(title,loc="left",weight="bold",pad=8)
        ax.set_ylabel(unit)
    for trial,color,linestyle in trials:
        data = trial.series
        speed_ax.plot(data[:,5],data[:,3],color=color,ls=linestyle,lw=2)
        look_ax.step(data[:,5],data[:,4],color=color,ls=linestyle,lw=1.8,where="post")
        if trial.departure:
            speed_ax.scatter(data[-1,5],data[-1,3],marker="X",color=color,s=64,edgecolors="white",lw=.8,zorder=4)
            for ax in (speed_ax,look_ax):
                ax.axvline(data[-1,5],color=color,lw=.85,ls=":",alpha=.8)
    speed_ax.set_ylim(bottom=0,top=max(cap,max(np.max(t.series[:,3]) for t,_,_ in trials))*1.12)
    speed_ax.tick_params(labelbottom=False)
    look_ax.set_xlim(-.3,course.length_m+.2)
    look_ax.set_xlabel("Distance along the circuit (m)")
    handles = [Line2D([0],[0],color=c,ls=ls,lw=2.5,label=t.label) for t,c,ls in trials]
    handles.append(Line2D([0],[0],marker="^",color=CONE_BLUE,ls="none",ms=5,label="Surveyed cones"))
    if any(t.departure for t,_,_ in trials):
        handles.append(Line2D([0],[0],marker="X",color=INK,ls="none",ms=6,label="First departure / contact"))
    fig.legend(handles=handles,loc="upper right",bbox_to_anchor=(.979,.866),frameon=False,
               ncol=len(handles),fontsize=8.5,columnspacing=1.15,handlelength=1.8)
    for j,(trial,color,_) in enumerate(trials):
        end=trial.series[-1]
        x=.07 + .50*j
        fig.text(x,.085,trial.label,color=color,weight="bold",fontsize=11)
        summary = f"{trial.event} at {end[5]:.2f} m, {end[0]:.2f} s"
        if trial.departure:
            summary += f"  ·  {end[3]:.2f} m/s at event"
        fig.text(x,.050,summary,color=INK,fontsize=10)
    output.parent.mkdir(parents=True,exist_ok=True)
    fig.savefig(output,dpi=160,facecolor="white")
    plt.close(fig)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("fixed_run",type=Path,help="completed fixed-speed trial directory")
    p.add_argument("adaptive_run",type=Path,help="completed adaptive trial at the same ceiling")
    p.add_argument("output",type=Path,help="destination PNG")
    args=p.parse_args()
    plt.rcParams.update({"font.family":"DejaVu Sans","axes.labelcolor":MUTED,"text.color":INK,
                         "axes.titlesize":12,"axes.labelsize":9.5})
    compare(args.fixed_run,args.adaptive_run,args.output)
