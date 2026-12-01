"""Plot vehicle ride height, depth fit and applied commands from two recorded lift trials."""
import argparse
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "autonomy"))
from recorded_schema import decode_record

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def rows(path):
    with path.open() as inp:
        return [decode_record(line) for line in inp]


def plot_lifts(initial, revised, output):
    fig, axes = plt.subplots(2, 2, figsize=(11.8, 5.6), sharex="col", sharey="row",
                             gridspec_kw={"height_ratios": (1.5, 1.)}, layout="constrained")
    fig.suptitle("Automatic restart with a pause 2 cm above the ground", fontsize=17)
    for col, (path, title) in enumerate(((initial, "Fixed ride-height tolerance"),
                                         (revised, "Measured resting height"))):
        truth = rows(path / "handling-truth.jsonl")
        frames = rows(path / "frames.jsonl")
        if len(truth) != len(frames) or any(a["sequence"]!=b["sequence"] for a,b in zip(truth,frames)):
            raise ValueError(f"Unmatched capture streams in {path}")
        if not any(r["phase"]=="low_hold" for r in truth):
            raise ValueError(f"Expected a low-held lift in {path}")
        event = next(r for r in truth if r["phase"]=="released")
        t0 = event["release_time_s"]
        start = event["start_time_s"]
        bounds = (start-t0-.25,1.5)
        times = np.array([r["sim_time_s"]-t0 for r in truth])
        height = np.array([r["xyz_m"][2]*100 for r in truth])
        est = [r["recovery"]["floor"]["height_error_m"] for r in frames]
        fit = np.array([x*100 if x is not None else np.nan for x in est])
        top, bottom = axes[:,col]
        top.set_title(title, loc="left", fontsize=13, fontweight="bold")
        top.plot(times,height,color="#263746",ls="--",lw=2.2,label="Simulated chassis")
        top.plot(times,fit,color="#0077a6",lw=1.25,label="Depth estimate")
        for phase in ("hold","low_hold"):
            mask = [r["phase"]==phase for r in truth]
            if not any(mask):
                continue
            lo, hi = times[mask][0], times[mask][-1]+float(np.median(np.diff(times)))
            for ax in (top, bottom):
                ax.axvspan(lo,hi,color="#9cbab9",alpha=.25,zorder=0)
            top.text((lo+hi)/2, 18 if phase=="hold" else 9,
                     "Held at\n24 cm" if phase=="hold" else "Held at\n2 cm",
                     ha="center",va="center",fontsize=9,color="#314c52")
        applied = [e for r in frames for e in r["applied_commands"]]
        t_cmd = np.array([e["apply_sim_ns"]*1e-9-t0 for e in applied])
        speed = np.array([e["speed_m_per_s"] for e in applied])
        bottom.step(t_cmd,speed,where="post",color="#ad4817",lw=2.)
        restart = next((t for t,v in zip(t_cmd,speed) if t>=start-t0 and v>0), None)
        if restart is not None:
            bottom.plot(restart,0.,"o",ms=6,color="#ad4817",zorder=4)
            label = f"{abs(restart):.2f} s {'after' if restart>=0 else 'before'} set-down"
            bottom.text(.025,.76,label,transform=bottom.transAxes,fontsize=10,color="#7e320d")
        else:
            bottom.text(.025,.76,"No forward command after lift",transform=bottom.transAxes,
                        fontsize=10,color="#7e320d")
        for ax in (top,bottom):
            ax.axvline(0,color="#48545b",ls=":",lw=1.4)
            ax.set_xlim(*bounds)
            ax.grid(axis="y",alpha=.23)
            ax.spines[["top","right"]].set_visible(False)
        top.set_ylim(-2.0,29.5)
        bottom.set_ylim(-.07,1.14)
        bottom.set_xlabel("Time from set-down (s)")
    axes[0,0].set_ylabel("Height above normal ride position (cm)")
    axes[1,0].set_ylabel("Applied drive target (m/s)")
    axes[0,0].legend(loc="upper left",ncol=2,frameon=False,fontsize=8)
    fig.savefig(output,dpi=165)
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("initial",type=Path)
    parser.add_argument("revised",type=Path)
    parser.add_argument("output",type=Path)
    args = parser.parse_args()
    plot_lifts(args.initial,args.revised,args.output)
