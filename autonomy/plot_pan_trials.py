"""Display independent rendered camera views and achieved pan through the east hairpin."""
import argparse
from pathlib import Path

from recorded_schema import decode_record

import matplotlib.pyplot as plt
import numpy as np

from run_pan_trials import ROOT, RULES


def plot(batch, output):
    rules = [rule for rule in RULES if (batch/f"hairpin-{rule}-1.json").is_file()]
    if not rules:
        raise ValueError(f"No first-repeat hairpin trials found in {batch}")
    fig = plt.figure(figsize=(max(7.,3.*len(rules)), 6.3), layout="constrained")
    grid = fig.add_gridspec(2, len(rules), height_ratios=(1, 1.45))
    curve = fig.add_subplot(grid[1,:])
    colors = {"fixed":"#464B55", "preview":"#006F9E", "coverage":"#A95A18",
              "hybrid":"#478344", "pursuit-preview":"#8654A3"}
    for col, rule in enumerate(rules):
        color = colors[rule]
        record = decode_record((batch/f"hairpin-{rule}-1.json").read_text())
        folder = ROOT/record["run"]
        with (folder/"frames.jsonl").open() as stream:
            rows = [decode_record(line) for line in stream]
        image = sorted(folder.glob("rgb-*.png"))[1]
        idx = int(image.stem.split("-")[-1])-1
        time = [r["simulation_time_s"] for r in rows]
        angle = np.degrees([r.get("pan",{}).get("estimated_angle_rad",0.) for r in rows])
        panel = fig.add_subplot(grid[0,col])
        panel.imshow(plt.imread(image))
        panel.set_title(rule.title(),color=color,weight="bold",fontsize=13)
        panel.set_xticks([])
        panel.set_yticks([])
        panel.set_xlabel(f"{angle[idx]:+.0f}° pan   ·   {len(rows[idx]['observations'])} cone observations")
        curve.plot(time,angle,lw=1.8,color=color,label=rule.title())
    curve.axvline(time[idx],ls="--",color="#777",lw=1.)
    curve.text(time[idx]+.3,54,f"Views above at {time[idx]:.1f} s",va="top",color="#444")
    curve.set(xlabel="Time since launch (s)",ylabel="Camera angle (°, positive left)",ylim=(-62,62),xlim=(0,time[-1]))
    curve.legend(loc="lower right",ncol=len(rules),frameon=False)
    curve.spines[["top","right"]].set_visible(False)
    curve.grid(axis="y",alpha=.22)
    fig.suptitle("Camera views on the east U-turn  ·  first matched drive",weight="bold",fontsize=15)
    fig.savefig(output,dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("batch",type=Path)
    p.add_argument("output",type=Path)
    args = p.parse_args()
    plot(args.batch,args.output)
