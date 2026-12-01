#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Draw the wheel targets selected at two recorded exposures of the first east fixed turn."""
import argparse
from pathlib import Path
import tomllib

from recorded_schema import current_profile_bytes, decode_record

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
import numpy as np


def draw(run, output):
    settings = tomllib.loads(current_profile_bytes((run / "policy_parameters.toml").read_bytes()).decode())
    rear_x = -settings["vehicle"]["wheelbase_m"] / 2
    with (run / "frames.jsonl").open() as stream:
        cases = {r["sequence"]: r for r in map(decode_record, stream) if r["sequence"] in (345, 364)}
    fig, axes = plt.subplots(1, 2, figsize=(8.9, 5.5), sharey=True)
    fig.subplots_adjust(left=.08, right=.97, top=.79, bottom=.19, wspace=.15)
    ink, path_color, cone_color = "#253f53", "#08725f", "#436da1"

    def view(points):
        x, y = np.asarray(points).T
        return y, x-rear_x

    panels = ((345, "bilateral_delaunay", "Last connected gate"), (364, "single_boundary", "Outer row past the old bearing limit"))
    for ax, (sequence, mode, title) in zip(axes, panels):
        p = cases[sequence]["policy"]
        if p["path_mode"] != mode or p["adaptive"] or p["preferred_lookahead_m"] != 1.:
            raise ValueError("Expected the original first east fixed recording at the specified captures")
        cone_estimates = {t["cone_id"]: t["xy"] for t in p["cone_estimates"]}
        if mode == "bilateral_delaunay":
            ids = set()
            for u, v in p["gate_cone_ids"]:
                ids.update((u, v))
                ax.plot(*view([cone_estimates[u], cone_estimates[v]]), color="#a3b3c5", lw=1.)
        else:
            ids = p["boundary_cone_ids"]
            ax.plot(*view(p["boundary_fit_points"]), color="#6986a5", lw=1.25)
        ax.scatter(*view(list(cone_estimates.values())), color="#d2d8de", marker="^", s=32)
        ax.scatter(*view([cone_estimates[i] for i in ids]), color=cone_color, marker="^", s=48, zorder=4)
        ax.add_patch(plt.Circle((0, 0), p["preferred_lookahead_m"], fill=False, ls="--", color="#93798f", lw=1.5))
        ax.plot(*view(p["path"]), color=path_color, lw=2.5)
        tx, ty = view(p["target"])
        ax.plot([0, tx], [0, ty], color=ink, lw=1., ls=":")
        ax.scatter(tx, ty, s=95, color="#c4531b", ec="white", lw=1., zorder=6)
        ax.scatter(0, 0, s=55, color=ink, marker="+", lw=2., zorder=5)
        ax.text(.03, .965, f"Capture {sequence}   ·   Target {p['lookahead_m']:.3f} m\n"
                f"Requested {p['speed_m_per_s']:.2f} m/s   ·   {np.rad2deg(p['steering_rad']):.1f}° left",
                transform=ax.transAxes, va="top", size=9.4, color=ink,
                bbox=dict(facecolor="white", alpha=.9, edgecolor="none", pad=3))
        ax.set(aspect="equal", title=title, xlabel="Left of rear axle (m)",
               xlim=(1.45, -.9), ylim=(-.25, 1.95))
        ax.spines[["top", "right"]].set_visible(False)
        ax.grid(color="#e5e8eb", lw=.55)
        ax.set_axisbelow(True)
    axes[0].set_ylabel("Forward from rear axle (m)")
    handles = [Line2D([], [], ls="", color=cone_color, marker="^", label="Selected cone estimate"),
               Line2D([], [], color=path_color, lw=2, label="Supported path"),
               Line2D([], [], color="#93798f", ls="--", label="Preferred 1 m circle"),
               Line2D([], [], ls="", color="#c4531b", marker="o", label="Wheel target")]
    fig.legend(handles=handles, loc="lower center", ncols=4, frameon=False, fontsize=9)
    fig.suptitle("Two decisions on the same east U-turn", y=.96, fontsize=17)
    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=160, bbox_inches="tight", pad_inches=.16)
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    draw(args.run, args.output)
