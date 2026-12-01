#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Find the first fixed-speed departure and compare two adaptive laps at that ceiling."""
from argparse import ArgumentParser, Namespace
import csv
import json
from pathlib import Path

from recorded_schema import recorded_object

from camera_setup import CAMERA_MODELS
from run import default_frames, run, run_directory


def sweep(drive):
    def trial(speed, adaptive):
        result = drive(speed, adaptive)
        if result not in {"completed_lap", "left_course", "safe_stop", "incomplete"}:
            raise RuntimeError(f"Trial at {speed:g} m/s needs review ({result})")
        return result

    highest_finish = None
    for half_steps in range(1, 21):
        speed = half_steps / 2
        outcome = trial(speed, False)
        if outcome == "completed_lap":
            highest_finish = speed
        if outcome == "left_course":
            trial(speed, False)
            comparisons = [trial(speed, True) for _ in range(2)]
            if highest_finish is not None:
                trial(highest_finish, False)
            return all(outcome == "completed_lap" for outcome in comparisons)
    raise RuntimeError("Reached the 10 m/s simulator command limit without observing a departure")


def drive(speed, adaptive, odometry="vo", imu_profile=None, camera_model="generic"):
    folder = run_directory()
    args = Namespace(course="circuit", fps=12, speed_m_per_s=speed, adaptive=adaptive, odometry=odometry, imu_profile=imu_profile, camera_model=camera_model,
                     plant="limited", initial_y_m=0., initial_yaw_deg=0., timeout=240,
                     record_camera=False, frames=default_frames("circuit", 12, speed, adaptive, "limited"))
    print(f"{odometry} {'adaptive' if adaptive else 'fixed'} {speed:g} m/s → {folder}", flush=True)
    result = run(args, folder)
    print(json.dumps(dict(outcome=result["trial_outcome"], first_departure=result["first_departure"],
                          lap=result["course_completion"]["lap_crossing"])), flush=True)
    return result["trial_outcome"]


if __name__ == "__main__":
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--camera-model", choices=CAMERA_MODELS, default="generic")
    parser.add_argument("--odometry", choices=("vo","vio","off"), default="vo")
    parser.add_argument("--imu-profile", help="override the default camera IMU parameters for VIO")
    parser.add_argument("--match-reference", action="store_true",
                        help="repeat the nine configurations in the recorded stereo VO experiment")
    args = parser.parse_args()
    if args.imu_profile and args.odometry != "vio":
        parser.error("--imu-profile requires --odometry vio")
    def trial(speed, adaptive):
        return drive(speed, adaptive, args.odometry, args.imu_profile, args.camera_model)
    if args.match_reference:
        reference = Path(__file__).resolve().parents[1] / "docs/speed-trials.csv"
        with reference.open() as stream:
            for row in map(recorded_object, csv.DictReader(stream)):
                outcome = trial(float(row["target_m_per_s"]), row["mode"] == "adaptive")
                if outcome not in {"completed_lap","left_course","safe_stop","incomplete"}:
                    raise RuntimeError(f"Review the trial verifier ({outcome})")
    else:
        raise SystemExit(0 if sweep(trial) else 1)
