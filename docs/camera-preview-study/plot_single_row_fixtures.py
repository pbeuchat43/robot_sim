"""Draw the physical placements and intended driving lines for the open-course guide."""
import math
from pathlib import Path
import sys

import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]/"autonomy"))
from courses import SINGLE_ROW_COURSES, get_course


def render():
    ink, mute, blue, green = "#223337", "#56666b", "#1354a2", "#007b64"
    plt.rcParams.update({"font.size":10, "axes.labelcolor":ink, "xtick.color":mute, "ytick.color":mute, "text.color":ink})
    fig, axes = plt.subplots(3, 1, figsize=(9.3, 7.7))
    fig.subplots_adjust(left=.11, right=.985, top=.84, bottom=.085, hspace=.34)
    fig.text(.095, .965, "Single-row cone courses", weight="bold", fontsize=20, va="top")
    fig.text(.095, .916, "Top view  ·  Initial heading along +X  ·  Distances in metres", color=mute, fontsize=11)
    legend = [Line2D([], [], marker="^", ms=6, linestyle="none", color=blue, label="Physical blue cones"),
              Line2D([], [], lw=2, color=green, label="Intended driving line"),
              Line2D([], [], ls=(0,(2,2)), color=ink, lw=1.8, label="Finish gate"),
              Line2D([], [], color=mute, lw=1.5, ls=":", label="Runout")]
    fig.legend(handles=legend, loc="upper left", bbox_to_anchor=(.086,.905), ncol=4, frameon=False,
               columnspacing=1.8, fontsize=9.5)
    for name, axis in zip(SINGLE_ROW_COURSES, axes):
        course = get_course(name)
        ys = [y for _,y in course.centerline] + [c.y for c in course.cones]
        middle = (min(ys)+max(ys))/2
        axis.set_aspect("equal")
        axis.set_xlim(-.55, 14.8)
        axis.set_ylim(middle-2, middle+2)
        axis.set_yticks(np.arange(math.ceil(middle-2), math.floor(middle+2)+1))
        axis.grid(color="#dee4e5", linewidth=.6)
        axis.spines[["top","right"]].set_visible(False)
        axis.spines[["bottom","left"]].set_color("#adbdbe")
        axis.tick_params(length=2.3, labelsize=8)
        finish = course.completion_station_m
        for start, end, color, style in ((0.,finish,green,"-"), (finish,course.length_m,mute,":")):
            line = np.asarray([course.pose(s)[:2] for s in np.linspace(start, end, 250)])
            axis.plot(*line.T, color=color, ls=style, lw=1.9)
        axis.scatter([c.x for c in course.cones], [c.y for c in course.cones], marker="^", s=26, color=blue, zorder=4)
        axis.annotate("", xy=(.7,0), xytext=(0,0),
                      arrowprops={"arrowstyle":"-|>", "color":green, "lw":1.8, "shrinkA":0, "shrinkB":0})
        axis.scatter(0, 0, color="white", edgecolor=green, linewidth=1.4, s=19, zorder=6)
        x,y,angle = course.pose(finish)
        normal = .60*np.array([-math.sin(angle), math.cos(angle)])
        gate = np.array([np.array([x,y])-normal, np.array([x,y])+normal])
        axis.plot(*gate.T, color=ink, lw=1.7, ls=(0,(2,2)))
        axis.set_title(f"{name}   ·   {course.cones[0].side} row", loc="left", fontsize=10.5, weight="bold", pad=2.8)
        axis.set_ylabel("Y (m)", fontsize=9)
    axes[-1].set_xlabel("X (m)", fontsize=9)
    fig.savefig(HERE/"single-row-fixtures.png", dpi=165)
    plt.close(fig)


if __name__ == "__main__":
    render()
