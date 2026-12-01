#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Run and score finite pan searches using the actual Isaac, RGB-D detector and drive socket."""
import argparse
from itertools import groupby
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time

from recorded_schema import decode_record

from pan_policy import PAN_RULES
from policy_parameters import DEFAULT_FILE, PROFILE_ENV

ROOT = Path(__file__).resolve().parents[1]
CASES = ["empty-" + rule for rule in PAN_RULES] + ["empty-zero", "reacquire", "reacquire-hold"]
FPS = 8


def lines(path):
    return [decode_record(s) for s in path.read_text().splitlines()]


def detector_group(runner_pid, namespace):
    """Only select the isolated process group that this runner started for its own detector."""
    children = Path(f"/proc/{runner_pid}/task/{runner_pid}/children").read_text().split()
    for child in map(int, children):
        if os.getpgid(child) != child:
            continue
        pending = [child]
        while pending:
            pid = pending.pop()
            proc = Path(f"/proc/{pid}")
            try:
                args = proc.joinpath("cmdline").read_bytes().split(b"\0")
                if (f"__ns:={namespace}".encode() in args and
                        any(a.rsplit(b"/", 1)[-1] == b"detector_node" for a in args)):
                    return child
                pending.extend(map(int, (proc / f"task/{pid}/children").read_text().split()))
            except FileNotFoundError:
                continue
    raise RuntimeError("Could not identify the launched detector's isolated process group")


def interrupt_detector(job, run, duration_frames):
    """Pause only the detector after startup, allowing rendering and wheel interlocks to continue."""
    truth = run / "pan-truth.jsonl"
    deadline = time.monotonic() + 240

    def wait_frame(number):
        while job.poll() is None and time.monotonic() < deadline:
            if truth.exists():
                complete = truth.read_bytes().split(b"\n")[:-1]
                if len(complete) >= number:
                    return decode_record(complete[-1])["sequence"]
            time.sleep(.025)
        raise RuntimeError(f"Capture {number} did not arrive in {run}")

    paused_after = wait_frame(12)
    setup = decode_record((run / "setup.json").read_text())
    group = detector_group(job.pid, setup["ros_namespace"])
    os.killpg(group, signal.SIGSTOP)
    try:
        resumed_after = wait_frame(paused_after + duration_frames)
    finally:
        os.killpg(group, signal.SIGCONT)
    return dict(paused_after_capture=paused_after, resumed_after_capture=resumed_after)


def launch(output, case, domain):
    record = output / (case + ".run")
    if record.exists():
        return ROOT / record.read_text().strip()
    empty = case.startswith("empty-")
    rule = {"reacquire": "pursuit-preview", "reacquire-hold": "preview"}.get(case, case.removeprefix("empty-"))
    env = dict(os.environ, ROS_DOMAIN_ID=str(domain))
    env.pop(PROFILE_ENV, None)
    if rule == "zero":
        rule = "preview"
        original = DEFAULT_FILE.read_text()
        profile, n = re.subn(r"(?m)^search_cycles = \d+", "search_cycles = 0", original)
        if n != 1:
            raise ValueError("Expected one search_cycles setting")
        zero = output / "zero.toml"
        zero.write_text(profile)
        env[PROFILE_ENV] = str(zero)
    args = [sys.executable, "autonomy/run.py", "--course", "bend", "--cone-layout", "authored",
            "--camera-model", "d455", "--initial-y-m", "30" if empty else ".14", "--odometry", "off",
            "--plant", "limited", "--fps", str(FPS), "--frames", "128" if empty else "64",
            "--pan-rule", rule, "--timeout", "300"]
    print(f"Running {case} on ROS domain {domain}", flush=True)
    with (output / (case + ".log")).open("w") as log:
        with subprocess.Popen(args, cwd=ROOT, env=env, stdout=subprocess.PIPE,
                              stderr=subprocess.STDOUT, text=True) as job:
            first = job.stdout.readline()
            log.write(first)
            log.flush()
            if not first.startswith("Run directory: "):
                raise RuntimeError(first)
            run = Path(first.removeprefix("Run directory: ").strip())
            if not empty:
                events = interrupt_detector(job, run, 12 if case == "reacquire-hold" else 6)
                (output / (case + ".events.json")).write_text(json.dumps(events, indent=2) + "\n")
            log.write(job.stdout.read())
            code = job.wait()
    verdict = decode_record((run / "verification.json").read_text())
    if code not in (0, 1) or verdict.get("error"):
        raise RuntimeError(f"Drive failed in {run}: {verdict}")
    record.write_text(str(run.relative_to(ROOT)) + "\n")
    return run


def score(output, case, run):
    rows = lines(run / "frames.jsonl")
    truth = lines(run / "pan-truth.jsonl")
    setup = decode_record((run / "setup.json").read_text())
    settings = setup["settings"]
    paired = list(zip(rows, truth, strict=True))
    pan = [r["pan"] for r in rows]
    checks = dict(
        captures=len(rows) == settings["frames"] and all(
            r["sequence"] == t["sequence"] == i for i, (r, t) in enumerate(paired, 1)),
        command_received=all(r["command"]["pan_command"] == t["pan_command"] for r, t in paired),
        fresh_path_support=all(r["pan"]["path_supported"] == (
            r["input_fresh"] and r["policy"]["state"] == "driving" and len(r["policy"]["path"]) >= 2) for r in rows),
        wheels_stopped_without_support=all(
            r["command"]["speed_m_per_s"] == r["command"]["steering_rad"] == 0.
            for r in rows if not r["pan"]["path_supported"]),
    )
    angle_errors = [abs(math.degrees(r["pan"]["estimated_angle_rad"] - t["pan_angle_rad"])) for r, t in paired]
    checks["exposure_angle"] = max(angle_errors) < 1e-8
    physical_deg = [math.degrees(t["pan_angle_rad"]) for t in truth]
    checks["bounded_slew"] = all(abs(a["command"] - b["command"]) * 60 <= 75/FPS + 1e-9
                                 for a, b in zip(pan, pan[1:]))
    matches = [r for r in rows if r["input_fresh"]]
    first_search = next((r for r in rows if r["pan"]["mode"] == "search"), None)
    report = dict(case=case, run=str(run.relative_to(ROOT)), pan_rule=settings["pan_rule"],
                  frames=len(rows), fresh_detector_frames=len(matches), observations=sum(
                      len(r["observations"]) for r in rows), max_angle_error_deg=max(angle_errors),
                  first_search_s=first_search["simulation_time_s"] if first_search else None)
    if case.startswith("empty-"):
        checks["empty_fresh_view"] = len(matches) == len(rows) and all(
            not r["observations"] and not r["pan"]["path_supported"] for r in rows)
        checks["stationary_chassis"] = all(r["truth_xy_yaw"] == rows[0]["truth_xy_yaw"] for r in rows)
        if case == "empty-zero":
            checks["disabled"] = first_search is None and all(
                p["search_phase"] == "disabled" and p["command"] == a == 0. for p, a in zip(pan, physical_deg))
        else:
            # Use the independent renderer shaft trace to measure the stop visits and dwell.
            visits = []
            for side, frames in groupby(enumerate(physical_deg),
                    key=lambda frame: round(frame[1]) if math.isclose(abs(frame[1]), 60., abs_tol=1e-8) else 0):
                indices = [index for index, _ in frames]
                if side:
                    first, last = indices[0], indices[-1]
                    visits.append(dict(angle_deg=side, arrival_s=rows[first]["simulation_time_s"],
                                       dwell_s=rows[last]["simulation_time_s"] - rows[first]["simulation_time_s"]))
            park = [r for r in rows if r["pan"]["mode"] == "parked"]
            checks.update(trigger=report["first_search_s"] == .5,
                          stop_order=[v["angle_deg"] for v in visits] == [60, -60, 60, -60],
                          dwell=all(v["dwell_s"] == 1. for v in visits),
                          centered_through_end=bool(park) and len(park) == len(rows) - park[0]["sequence"] + 1
                          and len(park) >= FPS and all(
                              r["pan"]["estimated_angle_rad"] == r["command"]["pan_command"] == 0.
                              and r["pan"]["search_extrema_completed"] == 4 for r in park))
            report.update(physical_stop_visits=visits, parked_s=park[0]["simulation_time_s"] if park else None)
    else:
        events = decode_record((output / (case + ".events.json")).read_text())
        resumed = next((r for r in rows if first_search and r["sequence"] > first_search["sequence"]
                        and r["input_fresh"] and r["pan"]["path_supported"]), None)
        checks.update(supported_before_dropout=any(r["pan"]["path_supported"] and r["command"]["speed_m_per_s"] > 0.
                          for r in rows[:events["paused_after_capture"]]),
                      search_on_stale_evidence=first_search is not None and not first_search["input_fresh"],
                      immediate_reacquisition=bool(resumed) and resumed["pan"]["mode"] == settings["pan_rule"]
                      and pan[resumed["sequence"] - 2]["mode"] == "search"
                      and resumed["command"]["speed_m_per_s"] > 0 and resumed["pan"]["search_extrema_completed"] == 0)
        report.update(events, reacquisition_capture=resumed["sequence"] if resumed else None,
                      phase_before_reacquisition=pan[resumed["sequence"] - 2]["search_phase"] if resumed else None,
                      angle_at_reacquisition_deg=physical_deg[resumed["sequence"] - 1] if resumed else None,
                      stale_frames=len(rows) - len(matches))
        if case == "reacquire-hold":
            checks["interrupted_extreme_hold"] = report["phase_before_reacquisition"] == "hold"
    report.update(checks=checks, passed=all(checks.values()))
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=ROOT / ".local/pan-search-validation")
    parser.add_argument("--report", type=Path, default=ROOT / "docs/pan-search-validation.json")
    parser.add_argument("--domain", type=int, default=89)
    parser.add_argument("--cases", nargs="+", choices=CASES, default=CASES)
    args = parser.parse_args()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    scores = [score(output, case, launch(output, case, args.domain)) for case in args.cases]
    report = dict(protocol="Closed-loop Isaac D455 on the authored bend at 8 Hz with a limited plant and odometry off. "
                  "Empty cases start 30 m left of the centerline. The zero control uses preview with search_cycles=0. "
                  "The on-course reacquisition cases temporarily suspend only their ROS detector process after 12 captures "
                  "and resume it after six or twelve more. Exposure angles come from the renderer's independent shaft history.",
                  reproduction="python3 autonomy/validate_pan_search.py --output .local/pan-search-validation-repeat",
                  passed=all(s["passed"] for s in scores),
                  cases=scores)
    args.report.write_text(json.dumps(report, indent=2) + "\n")
    print(f"{sum(s['passed'] for s in scores)} of {len(scores)} search cases passed, report in {args.report}")
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
