#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Write one CSV row per verified circuit trial, preserving the supplied run order."""
import argparse
from collections import Counter
import csv
from pathlib import Path
import sys

from recorded_schema import decode_record


def summarize(folders, output):
    repeats = Counter()
    writer = None
    for folder in folders:
        setup = decode_record((folder / "setup.json").read_text())["settings"]
        report = decode_record((folder / "verification.json").read_text())
        outcome = report.get("trial_outcome")
        if outcome not in {"completed_lap", "left_course", "safe_stop", "incomplete"}:
            raise ValueError(f"{folder} has no verified physical outcome ({outcome})")
        trial = report["speed_trial"]
        odometry = setup.get("odometry", "vo")
        control = "adaptive" if setup["adaptive"] else "fixed"
        condition = (odometry, control, setup["speed_m_per_s"])
        repeats[condition] += 1
        course = report["course_completion"]
        event = trial["first_departure"]
        lap = course["lap_crossing"]
        progress = (event["forward_progress_m"] if event else
                    lap["forward_station_m"] if lap else course["net_forward_progress_m"])
        rows = []
        with (folder / "frames.jsonl").open() as stream:
            for _, line in zip(range(trial["scored_frames"]), stream):
                rows.append(decode_record(line))
        metrics = report.get("odometry_metrics", {})
        gravity_times = [r["simulation_time_s"] for r in rows if r["vo"].get("gravity_rig_m_per_s2") is not None]
        imu_samples = sum(len(r.get("imu_samples", [])) for r in rows)
        entry = dict(run_directory=folder.name, odometry=odometry, mode=control, target_m_per_s=setup["speed_m_per_s"],
                     repeat=repeats[condition], outcome=outcome, first_event_progress_m=progress,
                     first_event_time_s=event["simulation_time_s"] if event else None,
                     first_event_kind=event["kind"] if event else None,
                     lap_time_s=lap["elapsed_s"] if outcome=="completed_lap" else None,
                     net_progress_m=course["net_forward_progress_m"], scored_time_s=trial["scored_time_s"],
                     mean_speed_m_per_s=trial["mean_speed_m_per_s"], peak_speed_m_per_s=trial["peak_speed_m_per_s"],
                     rms_center_offset_m=report["rms_center_offset_m"],
                     certified_cone_clearance_m=trial["certified_cone_clearance_m"],
                     certified_lane_margin_m=trial["certified_lane_margin_m"], scored_captures=len(rows),
                     matched_captures=report["exact_detector_results"], measured_capture_hz=report["measured_capture_hz"],
                     valid_motion_deltas=metrics.get("valid_deltas", report.get("vo_valid_deltas")),
                     final_position_error_m=metrics.get("final_position_error_m", report.get("vo_final_position_error_m")),
                     final_yaw_error_deg=metrics.get("final_yaw_error_deg", report.get("vo_final_yaw_error_deg")),
                     imu_samples=imu_samples, first_native_gravity_s=gravity_times[0] if gravity_times else None,
                     gravity_frames=len(gravity_times), local_cone_ids_matched_to_multiple_survey_cones=report["cone_estimation"]["ids_associated_to_multiple_cones"])
        if writer is None:
            writer = csv.DictWriter(output, fieldnames=entry.keys(), lineterminator="\n")
            writer.writeheader()
        writer.writerow({k: round(v, 6) if isinstance(v, float) else v for k, v in entry.items()})


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directories", nargs="+", type=Path)
    summarize(parser.parse_args().directories, sys.stdout)
