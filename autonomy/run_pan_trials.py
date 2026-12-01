#!/usr/bin/env python3
"""Run matched closed-loop camera pan experiments, saving the invocation and run directory."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import os
from pathlib import Path
import subprocess
import sys

from recorded_schema import decode_record

from pan_policy import PAN_RULES as RULES

ROOT = Path(__file__).resolve().parents[1]
CASES = {
    "one-row": ("variable-s-regular", 28, 0., "fixed", 1920, []),
    "fork": ("split-rejoin-regular", 20, -.15, "remembered", 1020, ["--mirror-course"]),
    "adaptive-fork": ("split-rejoin-regular", 20, -.15, "remembered", 1020, ["--mirror-course", "--adaptive"]),
    "hairpin": ("double-turnaround-j08", 18, 0., "remembered", 820, []),
    "angled-start": ("variable-s-regular", 28, 0., "fixed", 460, ["--initial-yaw-deg", "-35"]),
    "moderate-start": ("variable-s-regular", 28, 0., "fixed", 460, ["--initial-yaw-deg", "-17.5"]),
}


def drive(job, output, domain):
    case, rule, repeat = job
    course, station, offset, offset_mode, frames, flags = CASES[case]
    name = f"{case}-{rule}-{repeat}"
    record = output / f"{name}.json"
    if record.exists():
        return
    cli = ["autonomy/run.py", "--course", course, "--camera-model", "d455",
           "--plant", "limited", "--odometry", "vio", "--vio-motion", "screened",
           "--fps", "30", "--speed-m-per-s", "1", "--cone-layout", "missing",
           "--offset-mode", offset_mode, "--start-station-m", str(station), "--initial-y-m", str(offset),
           "--pan-rule", rule, "--frames", str(frames), "--timeout", str(max(400, int(.25*frames)+240)), *flags]
    log = output / f"{name}.log"
    print(f"Starting {name}", flush=True)
    with log.open("w") as stream:
        result = subprocess.run([sys.executable, *cli], cwd=ROOT, env=dict(os.environ, ROS_DOMAIN_ID=str(domain)),
                                stdout=stream, stderr=subprocess.STDOUT)
    lines = log.read_text().splitlines()
    run = Path(next(line.removeprefix("Run directory: ") for line in lines if line.startswith("Run directory: ")))
    report = decode_record((run / "verification.json").read_text())
    if result.returncode not in (0, 1) or report.get("error") or report.get("frames") != frames:
        raise RuntimeError(f"{name} failed to record its drive: {run}, {report.get('error')}")
    metadata = dict(case=case, rule=rule, repeat=repeat, run=str(run.relative_to(ROOT)), arguments=cli)
    record.write_text(json.dumps(metadata, indent=2)+"\n")
    print(f"Recorded {name} in {run.name}", flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("output", type=Path)
    p.add_argument("--cases", nargs="+", choices=CASES, default=list(CASES))
    p.add_argument("--rules", nargs="+", choices=RULES, default=RULES)
    p.add_argument("--repeat", nargs="+", type=int, default=[1])
    p.add_argument("--jobs", type=int, choices=(1, 2), default=2)
    p.add_argument("--domain", type=int, default=78)
    args = p.parse_args()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    jobs = [(c,r,n) for n in args.repeat for c in args.cases for r in args.rules]
    def lane(index):
        for job in jobs[index::args.jobs]:
            drive(job, output, args.domain+index)
    with ThreadPoolExecutor(args.jobs) as executor:
        list(executor.map(lane, range(args.jobs)))


if __name__ == "__main__":
    main()
