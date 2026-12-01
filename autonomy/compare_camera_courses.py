#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Run the calibrated camera comparison serially on one GPU and retain the run index."""
import argparse
import json
from pathlib import Path

from camera_setup import CAMERA_MODELS
from courses import SEEDS
from run import default_frames, run, run_directory


def settings(course, camera):
    bend = course == "bend"
    speed = 0.5 if bend else 2.5
    plant = "ideal" if bend else "limited"
    fps = 30
    return argparse.Namespace(
        course=course, camera_model=camera, fps=fps, speed_m_per_s=speed, adaptive=not bend,
        odometry="vio", imu_profile=None, plant=plant, initial_y_m=0.14 if bend else 0.0,
        initial_yaw_deg=0.0, timeout=480, record_camera=False,
        frames=375 if bend else default_frames(course, fps, speed, True, plant),
    )


def record_trial(config, index, trials):
    trial = dict(course=config.course, camera=config.camera_model, run=None, passed=None)
    trials.append(trial)
    for attempt in range(2):
        folder = run_directory()
        trial["run"] = folder.name
        index.write_text(json.dumps(trials, indent=2) + "\n")
        print(f"{config.course}  {config.camera_model}  {config.frames} frames  {folder}", flush=True)
        try:
            report = run(config, folder)
        except Exception as error:
            report = dict(passed=False, error=str(error))
            (folder / "verification.json").write_text(json.dumps(report, indent=2) + "\n")
            log = folder / "controller.log"
            if attempt == 0 and not (folder / "frames.jsonl").exists() and log.is_file():
                trace = log.read_text()
                if "listener.accept()" in trace and "TimeoutError: timed out" in trace:
                    trial["startup_timeout"] = folder.name
                    print("  Renderer timed out before the first capture. Retrying once.", flush=True)
                    continue
        break
    trial["passed"] = report["passed"]
    verdict = report.get("error") or report.get("trial_outcome")
    if verdict is None:
        verdict = "passed" if report["passed"] else ", ".join(k for k, v in report["checks"].items() if not v)
    print(f"  {verdict}", flush=True)
    index.write_text(json.dumps(trials, indent=2) + "\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--index", type=Path, required=True, help="write a new JSON index of run directories")
    parser.add_argument("--courses", nargs="+", choices=["bend", *SEEDS], default=["bend", "s-bend", "circuit"])
    parser.add_argument("--cameras", nargs="+", choices=CAMERA_MODELS[1:], default=list(CAMERA_MODELS[1:]))
    args = parser.parse_args()
    args.index.parent.mkdir(parents=True, exist_ok=True)
    with args.index.open("x") as stream:
        stream.write("[]\n")
    trials = []
    for course in args.courses:
        for camera in args.cameras:
            record_trial(settings(course, camera), args.index, trials)
    return 0 if all(t["passed"] for t in trials) else 1


if __name__ == "__main__":
    raise SystemExit(main())
