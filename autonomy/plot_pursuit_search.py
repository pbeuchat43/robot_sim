# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Plot capture 33 of the hairpin and the full finite search on the 35° start."""
import argparse
from itertools import groupby
import math
from pathlib import Path
import tomllib

from recorded_schema import current_profile_bytes, decode_record

import matplotlib.pyplot as plt
import numpy as np

from audit_pan import renderer_angle_error
from policy_parameters import recorded_parameter_file

ROOT = Path(__file__).resolve().parents[1]
INK, TEAL, AMBER, BLUE = "#17394d", "#007c71", "#b55e13", "#316796"


def run_folder(batch, name):
    return ROOT / decode_record((batch / f"{name}-1.json").read_text())["run"]


def geometry(ax, folder):
    with (folder / "frames.jsonl").open() as stream:
        row = next(r for r in map(decode_record, stream) if r["sequence"] == 33)
    pan, policy = row["pan"], row["policy"]
    setup = decode_record((folder / "setup.json").read_text())
    config = tomllib.loads(current_profile_bytes(recorded_parameter_file(folder, setup).read_bytes()).decode())
    pivot = np.array(config["pan"]["pivot_xyz_m"][:2])
    dx, dy, yaw = row["motion_used"]["delta"]
    rotation = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
    # Draw every point in the capture's current chassis frame, including the next shaft origin.
    next_pivot = [dx, dy] + rotation @ pivot
    wheel, gaze = np.array(policy["target"]), np.array(pan["offset_target_xy"])
    ray = gaze - next_pivot
    if not math.isclose(math.atan2(ray[1], ray[0]) - yaw, pan["preview_rad"], abs_tol=1e-10):
        raise ValueError("Predicted shaft and recorded gaze bearing disagree")
    ax.plot(*np.array(policy["path"]).T, color=INK, lw=1.7, label="Selected path")
    cone = next(t["xy"] for t in policy["cone_estimates"] if t["cone_id"] == pan["boundary_cone_id"])
    ax.scatter(*cone, marker="^", color=INK, s=54)
    ax.annotate(f"Inside cone {pan['boundary_cone_id']}", cone, xytext=(8, 0),
                textcoords="offset points", va="center", color=INK)
    ax.plot(*np.array([next_pivot, wheel]).T, "--", color=AMBER, lw=2, label="Ray to wheel target")
    ax.plot(*np.array([next_pivot, gaze]).T, color=TEAL, lw=2.5, label="Ray to gaze target")
    ax.annotate("", xy=gaze, xytext=wheel, arrowprops=dict(arrowstyle="->", color=TEAL, lw=1.5))
    ax.scatter(*next_pivot, s=40, c=INK, zorder=5)
    ax.scatter(*wheel, s=42, c=AMBER, marker="D", zorder=5)
    ax.scatter(*gaze, s=64, color=TEAL, marker="o", facecolors="white", linewidths=2, zorder=5)
    for point, label, shift, color in [
            (next_pivot, "Predicted shaft pivot", (-10, -20), INK),
            (wheel, "Wheel target", (6, -19), AMBER),
            (gaze, f"Gaze target · {math.degrees(pan['preview_rad']):.1f}° left\n{pan['lateral_offset_m']:.2f} m inside",
             (5, 10), TEAL)]:
        ax.annotate(label, point, xytext=shift, textcoords="offset points", color=color)
    ax.set(xlim=(-.25, 1.45), ylim=(-.31, .8), xlabel="Forward in the current chassis frame (m)",
           ylabel="Left (m)", aspect="equal")
    ax.set_title("Hairpin · pursuit-preview, capture 33", loc="left")
    ax.legend(loc="upper left", bbox_to_anchor=(0, -.21), ncol=3, borderaxespad=0, fontsize=8.8)


def search(ax, folder):
    setup = decode_record((folder / "setup.json").read_text())["settings"]
    delay_ns = round(setup["command_delay_ms"] * 1e6)
    with (folder / "frames.jsonl").open() as stream, (folder / "pan-truth.jsonl").open() as truth_stream:
        rows = list(map(decode_record, stream))
        angles = []
        for row, truth in zip(rows, map(decode_record, truth_stream), strict=True):
            renderer_angle_error(row, truth, delay_ns)
            angles.append(math.degrees(truth["pan_angle_rad"]))
    times = [r["simulation_time_s"] for r in rows]
    ax.plot(times, angles, color=BLUE, lw=2.3, label="Rendered shaft angle")
    for phase, indices in groupby(range(len(rows)), key=lambda i: rows[i]["pan"]["search_phase"]):
        indices = list(indices)
        first, last = indices[0], indices[-1]
        if phase == "hold":
            end = times[last+1] if last+1 < len(rows) else times[last]
            ax.axvspan(times[first], end, color=TEAL, alpha=.14, lw=0,
                       label="Hold at stop" if not rows[first]["pan"]["search_extrema_completed"] else None)
            ax.text((times[first]+end)/2, 0., f"{end-times[first]:.1f} s", ha="center",
                    va="center", rotation=90, color=TEAL, fontsize=9)
        elif phase == "parked":
            ax.annotate(f"Parked at {times[first]:.2f} s", (times[first], angles[first]),
                        xytext=(4, 13), textcoords="offset points", color=INK, fontsize=10)
    ax.set(xlim=(0, times[-1]), ylim=(-70, 70), xticks=range(0, 16, 2), yticks=range(-60, 61, 30),
           xlabel="Simulation time (s)", ylabel="Shaft angle (°, left positive)")
    ax.set_title("35° angled start · preview mode", loc="left")
    ax.legend(loc="upper left", bbox_to_anchor=(0, -.21), ncol=2, borderaxespad=0, fontsize=8.8)


def plot(batch, output):
    with plt.rc_context({"axes.titleweight": "bold", "axes.titlesize": 13, "axes.titlepad": 13,
                         "axes.labelcolor": INK, "axes.labelsize": 10, "text.color": INK,
                         "xtick.color": INK, "ytick.color": INK, "legend.frameon": False}):
        fig, (left, right) = plt.subplots(1, 2, figsize=(12.8, 4.6), gridspec_kw={"width_ratios": (1, 1.3)})
        fig.subplots_adjust(left=.06, right=.985, bottom=.27, top=.88, wspace=.20)
        geometry(left, run_folder(batch, "hairpin-pursuit-preview"))
        search(right, run_folder(batch, "angled-start-preview"))
        for ax in (left, right):
            ax.spines[["top", "right"]].set_visible(False)
            ax.spines[["bottom", "left"]].set_color("#9aafb8")
            ax.grid(alpha=.28, lw=.6, color="#acbac0")
            ax.set_axisbelow(True)
        fig.savefig(output, dpi=160, bbox_inches="tight", pad_inches=.15)
        plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("batch", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    plot(args.batch, args.output)
