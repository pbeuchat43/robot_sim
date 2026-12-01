#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Compare verified zero and fixed-delay drives in matched pairs."""
import argparse
import json
import math
from pathlib import Path

from recorded_schema import decode_record

from summarize_camera_trials import CourseLocation, percentile


def experiment(setup):
    """Exclude reporting and test source changes from the driving input comparison."""
    settings = {k:v for k,v in setup["settings"].items() if k not in ("command_delay_ms", "timeout")}
    runtime = {"run.py", "render_drive.py", "drive.py", "command_output.py", "plant.py", "policy_parameters.py","command_timing.py", "policy.py",
               "courses.py", "imu.py", "odometry.py", "camera_setup.py", "imu_publisher.py", "odometry-env.sh",
               "pan_policy.py", "pursuit_gaze.py", "pan_imu.py", "pan_servo.py"}
    sources = {name:sha for name,sha in setup["source_sha256"].items()
               if not name.startswith("autonomy/") or Path(name).name in runtime}
    return dict(settings=settings, policy_parameters_sha256=setup.get("policy_parameters_sha256"), isaac_version=setup["isaac_version"],
                engine_sha256=setup["engine"]["engine_sha256"],
                imu_profile_sha256=setup.get("effective_imu_profile_sha256"), sources=sources)


def summarize(folder, config):
    report = decode_record((folder/"verification.json").read_text())
    if report.get("checks", {}).get("command_timing") is not True:
        raise ValueError(f"{folder}: verifier did not confirm the command timing")
    audit = report["command_timing"]
    if audit["scope"] != "entire_recording" or audit["delay_ms"] != config["command_delay_ms"]:
        raise ValueError(f"{folder}: command audit scope or delay differs from setup")
    scored = report["frames"]
    projection = CourseLocation(config["course"])
    offsets, examples = [], []
    host_command_ages_ms = []
    first_capture_ns = last_capture_ns = None
    coverage = dict(captures=0,exact_detections=0,fresh_frames=0,valid_odometry_deltas=0,imu_samples=0)
    count = matched = fresh = valid = stops = stops_after_driving = applications = 0
    min_age = max_age = first_moving_application = None
    driving = False
    first_at_1_m_per_s = None
    with (folder/"frames.jsonl").open() as frames:
        for count, line in enumerate(frames, 1):
            row = decode_record(line)
            if row["sequence"] != count:
                raise ValueError(f"{folder}: unexpected sequence at row {count}")
            coverage["captures"] = count
            coverage["exact_detections"] += int(row["detector_matched"])
            coverage["fresh_frames"] += int(row["input_fresh"])
            coverage["valid_odometry_deltas"] += int(count > 1 and row["vo"]["valid"])
            coverage["imu_samples"] += len(row.get("imu_samples", []))
            for event in row["applied_commands"]:
                applications += 1
                age = (event["apply_sim_ns"]-event["capture_sim_ns"])/1e6
                min_age = age if min_age is None else min(min_age, age)
                max_age = age if max_age is None else max(max_age, age)
                if len(examples)<3 or (first_moving_application is None and event["speed_m_per_s"]>0):
                    switch = dict(event, reported_at_sequence=count)
                    if len(examples)<3:
                        examples.append(switch)
                    if first_moving_application is None and event["speed_m_per_s"]>0:
                        first_moving_application = switch
            if count <= scored:
                last_capture_ns = row["acquisition_ns"]
                if first_capture_ns is None:
                    first_capture_ns = last_capture_ns
                host_command_ages_ms.append((row["timing"]["command_sent_ns"]-last_capture_ns)/1e6)
                if first_at_1_m_per_s is None and row["plant"]["speed_m_per_s"] >= 1.0:
                    first_at_1_m_per_s = row["simulation_time_s"]
                offsets.append(abs(projection.at(row)["center_offset_m"]))
                matched += int(row["detector_matched"])
                fresh += int(row["input_fresh"])
                valid += int(count > 1 and row["vo"]["valid"])
                stopped = row["command"]["speed_m_per_s"] == 0
                stops += int(stopped)
                stops_after_driving += int(stopped and driving)
                driving |= not stopped
    if not (0 < scored <= count == config["frames"] == audit["submitted_count"]
            and applications == audit["applied_count"] and count-applications == audit["pending_at_end"]):
        raise ValueError(f"{folder}: inconsistent recorded, scored or applied command counts")
    offsets.sort()
    speed = report.get("speed_trial", {})
    lap = report.get("course_completion", {}).get("lap_crossing")
    clean = report.get("trial_outcome") == "completed_lap" if speed else None
    return dict(run=folder.name, command_delay_ms=config["command_delay_ms"],
                passed=report["passed"], outcome=report.get("trial_outcome"),
                failed_checks=[name for name,passed in report["checks"].items() if not passed],
                recorded_frames=count, scored_frames=scored, course_progress_m=report["course_progress_m"],
                recorded_sensor_coverage=coverage,
                clean_lap=clean, lap_time_s=lap["elapsed_s"] if clean else None,
                rms_center_offset_m=report["rms_center_offset_m"],
                p95_abs_center_offset_m=percentile(offsets, .95), max_abs_center_offset_m=offsets[-1],
                min_lane_margin_m=report["min_body_to_boundary_margin_m"],
                min_cone_clearance_m=report["min_body_to_cone_clearance_m"],
                first_boundary_exit=speed.get("first_boundary_exit"), first_cone_contact=speed.get("first_cone_contact"),
                settled_stop=speed.get("settled_stop"), zero_target_frames=stops,
                zero_target_frames_after_first_drive=stops_after_driving,
                reported_mean_speed_m_per_s=speed.get("mean_speed_m_per_s"), peak_speed_m_per_s=speed.get("peak_speed_m_per_s"),
                first_capture_at_1_m_per_s_s=first_at_1_m_per_s,
                host_capture_hz=(scored-1)*1e9/(last_capture_ns-first_capture_ns) if scored>1 else None,
                host_capture_to_command_p95_ms=percentile(sorted(host_command_ages_ms),.95),
                detector_matches=matched, fresh_frames=fresh,
                valid_odometry_deltas=valid if config["odometry"] != "off" else None,
                odometry_intervals=scored-1 if config["odometry"] != "off" else None,
                applications=dict(**audit, min_age_ms=min_age, max_age_ms=max_age, first_applications=examples,
                                  first_positive_speed_target=first_moving_application))


def compare_pair(zero_folder, delayed_folder):
    folders = (zero_folder, delayed_folder)
    setups = [decode_record((folder/"setup.json").read_text()) for folder in folders]
    configs = [s["settings"] for s in setups]
    if configs[0]["command_delay_ms"] != 0 or not configs[1]["command_delay_ms"] > 0:
        raise ValueError("Each pair needs a zero-delay run followed by a positive-delay run")
    reference, other = map(experiment, setups)
    if reference != other:
        different = sorted(k for k in reference if reference[k] != other[k])
        settings = sorted(k for k in reference["settings"].keys() | other["settings"].keys()
                          if reference["settings"].get(k) != other["settings"].get(k))
        raise ValueError(f"{zero_folder} and {delayed_folder}: unmatched experiment inputs {different}, settings {settings}")
    zero, delayed = [summarize(folder, config) for folder,config in zip(folders, configs)]
    differences = {key:delayed[key]-zero[key] if delayed[key] is not None and zero[key] is not None else None
                   for key in ("lap_time_s", "course_progress_m", "rms_center_offset_m", "p95_abs_center_offset_m",
                               "max_abs_center_offset_m", "min_lane_margin_m", "min_cone_clearance_m",
                               "zero_target_frames_after_first_drive")}
    return dict(experiment=reference, zero=zero, delayed=delayed, delayed_minus_zero=differences)


def indexed_pairs(index, course=None):
    runs_root = Path(__file__).resolve().parents[1]/".local/runs"
    groups = {}
    seen_runs = set()
    for entry in decode_record(index.read_text()):
        if course is not None and entry.get("course") != course:
            continue
        number = entry.get("pair")
        delay = entry.get("command_delay_ms")
        name = entry.get("run")
        if (type(number) is not int or number < 1 or type(delay) not in (int,float) or not math.isfinite(delay)
                or delay < 0 or not isinstance(name,str) or Path(name).name != name or name in ("","..",".")):
            raise ValueError(f"{index}: incomplete or invalid pair entry {entry}")
        if name in seen_runs:
            raise ValueError(f"{index}: repeated run {name}")
        seen_runs.add(name)
        group = groups.setdefault(number, {})
        if delay in group:
            raise ValueError(f"{index}: repeated delay {delay} in pair {number}")
        folder = index.parent/name
        if not folder.is_dir():
            folder = runs_root/name
        setup = folder/"setup.json"
        if not setup.is_file() or decode_record(setup.read_text())["settings"].get("command_delay_ms") != delay:
            raise ValueError(f"{index}: missing or inconsistent {name}/setup.json for pair {number}, delay {delay}")
        group[delay] = folder
    if not groups or (course is None and sorted(groups) != list(range(1,len(groups)+1))):
        raise ValueError(f"{index}: missing numbered pair")
    pairs = []
    for number, group in sorted(groups.items()):
        if len(group) != 2 or 0 not in group:
            raise ValueError(f"{index}: pair {number} requires a zero and a positive delay")
        pairs.append((group[0],group[max(group)]))
    return pairs


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path, nargs="*", help="zero and delayed run directories, in pairs")
    parser.add_argument("--index", type=Path, help="use a matched run_command_latency_trials.py index")
    parser.add_argument("--output", type=Path, help="save JSON to this file (default stdout)")
    args = parser.parse_args(argv)
    if bool(args.runs) == bool(args.index) or len(args.runs)%2:
        parser.error("choose --index or an even number of run directories")
    runs = indexed_pairs(args.index) if args.index else zip(args.runs[::2],args.runs[1::2])
    pairs = [dict(pair=i, **compare_pair(a,b)) for i,(a,b) in enumerate(runs,1)]
    result = dict(
        scope="Driving and perception use the verifier-scored captures through first lap crossing or end of run. "
              "Lap time is reported for clean verified laps. Zero-target counts refer to issued decisions. "
              "Command applications are audited over the entire recording.",
        pairs=pairs)
    output = json.dumps(result, indent=2, allow_nan=False)
    if args.output:
        args.output.write_text(output+"\n")
    else:
        print(output)


if __name__ == "__main__":
    main()
