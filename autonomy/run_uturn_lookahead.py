# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Run matched Isaac Sim approaches to each end of the J08 shuttle."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import itertools
import json
import os
from pathlib import Path
import re
import subprocess
import sys

from recorded_schema import decode_record

from policy_parameters import DEFAULT_FILE, PROFILE_ENV
from variable_s import ROOT


# Matched approach poses, each 3.35 m before its end of the shuttle.
STATIONS = {"east": 18.0, "west": 78.568890064}
LAYOUTS = {"original": "missing", "marked": "smooth-outer"}
LOOKAHEADS = (0.5, 0.6, 0.7, 0.8, 0.9, 1.0)
FRAMES = 820


def trial(output, task, domain, frames, initial_y):
    layout, end, lookahead = task
    label = f"{layout}-{end}-{lookahead:.1f}"
    manifest = output / (label + ".json")
    if manifest.exists():
        previous = decode_record(manifest.read_text())
        arguments = previous["arguments"]
        if (int(arguments[arguments.index("--frames") + 1]) != frames or
                float(arguments[arguments.index("--initial-y-m") + 1]) != initial_y):
            raise ValueError(f"Use a separate output directory when changing the observation window or start offset: {manifest}")
        return
    profile = output / (label + ".toml")
    text, n = re.subn(r"(?m)^lookahead_m\s*=\s*[\d.]+", f"lookahead_m = {lookahead:.1f}",
                      DEFAULT_FILE.read_text())
    # The original wheel sweep moved both targets together.
    text, camera_keys = re.subn(r"(?m)^pursuit_preview_radius_m\s*=\s*[\d.]+",
                                "pursuit_preview_radius_m = 0.0", text)
    if n != 1 or camera_keys != 1:
        raise ValueError("Expected one wheel and one camera radius setting")
    profile.write_text(text)
    args = ["autonomy/run.py", "--course", "double-turnaround-j08", "--cone-layout", LAYOUTS[layout],
            "--start-station-m", str(STATIONS[end]), "--initial-y-m", f"{initial_y:g}", "--no-adaptive",
            "--offset-mode", "remembered", "--pan-rule", "pursuit-preview", "--camera-model", "d455",
            "--plant", "limited", "--odometry", "vio", "--vio-motion", "screened",
            "--fps", "30", "--speed-m-per-s", "1", "--frames", str(frames), "--timeout", "480"]
    env = dict(os.environ, **{PROFILE_ENV: str(profile), "ROS_DOMAIN_ID": str(domain)})
    log = output / (label + ".log")
    print(f"Starting {label}", flush=True)
    with log.open("w") as handle:
        result = subprocess.run([sys.executable, *args], cwd=ROOT, env=env, stdout=handle,
                                stderr=subprocess.STDOUT)
    run_line = next((s for s in log.read_text().splitlines() if s.startswith("Run directory: ")), None)
    if run_line is None:
        raise RuntimeError(f"Simulator failed to start; see {log}")
    run = Path(run_line.removeprefix("Run directory: "))
    report = decode_record((run / "verification.json").read_text())
    if result.returncode not in (0, 1) or report.get("error") or report.get("frames") != frames:
        raise RuntimeError(f"Trial {label} incomplete; see {log} and {run}")
    if (run / "policy_parameters.toml").read_bytes() != profile.read_bytes():
        raise RuntimeError(f"Unexpected recorded parameters in {run}")
    record = dict(layout=layout, end=end, lookahead_m=lookahead, run=str(run.relative_to(ROOT)), arguments=args)
    temp = manifest.with_suffix(".tmp")
    temp.write_text(json.dumps(record, indent=2) + "\n")
    temp.replace(manifest)
    print(f"Recorded {label} in {run.name}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--layouts", nargs="+", choices=LAYOUTS, default=list(LAYOUTS))
    parser.add_argument("--ends", nargs="+", choices=STATIONS, default=list(STATIONS))
    parser.add_argument("--lookaheads", nargs="+", type=float, choices=LOOKAHEADS, default=LOOKAHEADS)
    parser.add_argument("--jobs", type=int, choices=(1, 2), default=2)
    parser.add_argument("--domain", type=int, default=82)
    parser.add_argument("--frames", type=int, default=FRAMES, help="capture count per run (default 820)")
    parser.add_argument("--initial-y-m", type=float, default=0., help="initial lateral offset in metres")
    args = parser.parse_args()
    if args.frames < 1:
        parser.error("--frames must be positive")
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    jobs = [(layout, end, length) for layout, length, end in
            itertools.product(args.layouts, args.lookaheads, args.ends)]
    def lane(index):
        for task in jobs[index::args.jobs]:
            trial(output, task, args.domain + index, args.frames, args.initial_y_m)
    with ThreadPoolExecutor(args.jobs) as executor:
        list(executor.map(lane, range(args.jobs)))


if __name__ == "__main__":
    main()
