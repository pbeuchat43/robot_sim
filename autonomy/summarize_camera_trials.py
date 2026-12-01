#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Summarize archived closed-loop camera runs. Requires only Python's standard library."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
import sys

from recorded_schema import decode_record

from courses import get_course
from evaluate import RADIUS_M, SurveyProjection, lateral


# Durations use two Linux monotonic timestamps unless explicitly marked as a duration.
TIMING = {
    "render_rgbd": ("acquisition_ns", "rgbd_ready_ns"),
    "render_stereo_after_rgbd": ("rgbd_ready_ns", "render_ready_ns"),
    "render_all": ("acquisition_ns", "render_ready_ns"),
    "handoff_decode": ("render_ready_ns", "controller_input_ready_ns"),
    "input_to_frame_publish": ("controller_input_ready_ns", "frame_publish_start_ns"),
    "frame_publish": ("frame_publish_start_ns", "frame_publish_end_ns"),
    "publish_to_detector_start": ("frame_publish_start_ns", "detector_started_ns"),
    "detector_work": ("detector_started_ns", "detector_completed_ns"),
    "detector_preprocess": ("detector_preprocess_ns",),
    "detector_inference": ("detector_inference_ns",),
    "detector_postprocess": ("detector_postprocess_ns",),
    "detector_completion_to_callback": ("detector_completed_ns", "detector_callback_ns"),
    "publish_to_detector_callback": ("frame_publish_start_ns", "detector_callback_ns"),
    "odometry_update": ("odometry_start_ns", "odometry_end_ns"),
    "policy_step": ("policy_start_ns", "policy_end_ns"),
    "decision_to_socket_send": ("policy_end_ns", "command_sent_ns"),
    "capture_to_command_sent": ("acquisition_ns", "command_sent_ns"),
}


def percentile(values, fraction):
    p = fraction * (len(values) - 1)
    lo = math.floor(p)
    return values[lo] + (p - lo) * (values[min(lo + 1, len(values) - 1)] - values[lo])


def distribution(values):
    observed = [v for v in values if v is not None]
    finite = sorted(v for v in observed if math.isfinite(v) and v >= 0)
    return dict(n=len(finite), invalid=len(observed)-len(finite),
                median=percentile(finite, .5) if finite else None, p95=percentile(finite, .95) if finite else None)


def cadence(stamps):
    n = sum(v is not None for v in stamps)
    intervals = [b-a for a, b in zip(stamps, stamps[1:]) if a is not None and b is not None]
    positive = [dt for dt in intervals if dt > 0]
    result = dict(n=n, hz=None, intervals=len(positive), nonincreasing_intervals=len(intervals)-len(positive),
                  intervals_over_30hz_period=sum(30*dt > 1_000_000_000 for dt in positive) if positive else None)
    # Only a complete sequence of event timestamps defines this run-level throughput.
    if n >= 2 and n == len(stamps) and len(positive) == n-1:
        result["hz"] = (n-1)*1e9/(stamps[-1]-stamps[0])
    return result


def timing_summary(rows):
    stamps = [dict(row.get("timing") or {}, acquisition_ns=row["acquisition_ns"]) for row in rows]
    durations = {}
    for key, fields in TIMING.items():
        values = []
        for capture in stamps:
            if all(capture.get(f) is not None for f in fields):
                delta = capture[fields[-1]]
                if len(fields) == 2:
                    delta -= capture[fields[0]]
                values.append(delta/1e6)
        durations[key] = distribution(values)
    for key in ("detector_age_ms", "command_age_ms"):
        durations[key.removesuffix("_ms")] = distribution(r.get(key) for r in rows)
    durations["tracker_reported_update"] = distribution(r["vo"].get("elapsed_ms") for r in rows)
    pre_send = [r["acquisition_ns"] + round(r["command_age_ms"]*1e6) if r.get("command_age_ms") is not None else None
                for r in rows]
    return dict(capture=cadence([r["acquisition_ns"] for r in rows]),
                control_socket_send=cadence([t.get("command_sent_ns") for t in stamps]),
                control_freshness_check=cadence(pre_send), latency_ms=durations)


class CourseLocation:
    def __init__(self, name):
        self.name = name
        self.course = None if name == "bend" else get_course(name)
        self.projection = SurveyProjection(self.course) if self.course else None

    def at(self, row):
        x, y = row["truth_xy_yaw"][:2]
        if self.course:
            station, offset = self.projection.project(x, y)
            end = 0.
            for index, segment in enumerate(self.course.segments, 1):
                end += segment.length
                if station <= end + 1e-7:
                    break
            k = segment.curvature
            turn = "left" if k > 0 else "right" if k < 0 else "straight"
        else:
            station = RADIUS_M * math.atan2(x, RADIUS_M-y)
            offset, index, turn = lateral(x, y), 1, "left"
        return dict(sequence=row["sequence"], simulation_time_s=row["simulation_time_s"],
                    station_m=station, center_offset_m=offset, segment=index, turn=turn)


def stop_causes(row, odometry):
    if row["command"]["speed_m_per_s"] != 0:
        return None
    causes = []
    if row["detector_matched"] is False:
        causes.append("detector_missing")
    elif row.get("input_fresh") is False:
        causes.append("detector_stale")
    if odometry != "off" and row["vo"].get("valid") is False:
        causes.append("odometry:" + row["vo"].get("reason", "invalid"))
    policy = row["policy"]
    if policy.get("speed_m_per_s") == 0 and not policy.get("reason", "").startswith("missing_or_discontinuous_vo"):
        causes.append("policy:" + policy.get("reason", "stopped"))
    return "+".join(causes) or "unspecified_stop"


def episodes(rows, reasons, location):
    events = []
    for index, (row, reason) in enumerate(zip(rows, reasons)):
        if not reason:
            continue
        new = (index == 0 or reasons[index-1] != reason or
               rows[index-1]["sequence"] + 1 != row["sequence"])
        if new:
            events.append(dict(reason=reason, start=location.at(row), frames=0,
                               min_cone_observations=None, max_cone_observations=None))
        event = events[-1]
        event["end"] = location.at(row)
        event["frames"] += 1
        if row.get("observations") is not None:
            n = len(row["observations"])
            for key, op in (("min_cone_observations", min), ("max_cone_observations", max)):
                event[key] = n if event[key] is None else op(event[key], n)
    return events


def tracking_summary(rows, location, mode, report):
    metrics = report.get("odometry_metrics") or {}
    motions = [r["vo"] for r in rows]
    first_valid = next((i for i, m in enumerate(motions) if m.get("valid") is True), None)
    losses = [m.get("reason", "invalid") if first_valid is not None and i > first_valid and m.get("valid") is False else None
              for i, m in enumerate(motions)]
    gravity_reported = [r for r in rows if "gravity_rig_m_per_s2" in r["vo"]]
    gravity = [r for r in gravity_reported if r["vo"]["gravity_rig_m_per_s2"] is not None]
    registered = [m["imu"]["registered_count"] for m in motions if (m.get("imu") or {}).get("registered_count") is not None]
    valid_flags = [m["valid"] for m in motions[1:] if type(m.get("valid")) is bool]
    result = dict(backend=metrics.get("backend") or next((m["backend"] for m in motions if m.get("backend")), None),
                  intervals=len(rows)-1 if mode != "off" and rows else None,
                  reported_validity_intervals=len(valid_flags) if mode != "off" and rows else None,
                  valid_deltas=sum(valid_flags) if mode != "off" and len(rows) > 1 and valid_flags else None,
                  first_valid_delta=location.at(rows[first_valid]) if first_valid is not None else None,
                  invalid_reasons=dict(Counter(m.get("reason", "invalid") for m in motions[1:] if m.get("valid") is False)) if mode != "off" else {},
                  loss_after_first_valid=episodes(rows, losses, location), gravity_field_frames=len(gravity_reported),
                  native_gravity_frames=len(gravity) if gravity_reported else None,
                  first_native_gravity=location.at(gravity[0]) if gravity else None,
                  last_gravity_rig_m_per_s2=gravity[-1]["vo"]["gravity_rig_m_per_s2"] if gravity else None,
                  registered_imu_samples=sum(registered) if registered else None, imu_count_frames=len(registered))
    for key in ("final_position_error_m", "max_position_error_m", "final_yaw_error_deg"):
        result[key] = metrics.get(key, report.get("vo_" + key))
    return result


def camera_configuration(rows):
    first = rows[0] if rows else {}
    camera = first.get("camera_calibration") or {}
    imu = first.get("imu_calibration") or {}
    return dict(rgb_wh=[camera["rgb"][k] for k in ("width", "height")] if "rgb" in camera else None,
                left_wh=[camera["left"][k] for k in ("width", "height")] if "left" in camera else None,
                right_wh=[camera["right"][k] for k in ("width", "height")] if "right" in camera else None,
                baseline_m=camera.get("baseline_m"), gyro_hz=imu.get("gyro_rate_hz", imu.get("rate_hz")),
                accel_hz=imu.get("accel_rate_hz", imu.get("rate_hz")))


def exit_gate(course, completion):
    if not course or course.closed:
        return None
    gate = completion.get("required_station_m", course.completion_station_m)
    crossing = next((entry for entry in completion.get("gates", []) if math.isclose(entry["station_m"], gate)), None)
    return dict(station_m=gate, reached=bool(crossing) if "gates" in completion else None,
                sequence=crossing["sequence"] if crossing else None,
                simulation_time_s=crossing["simulation_time_s"] if crossing else None)


def read_object(path):
    return decode_record(path.read_text()) if path.is_file() else {}


def read_frames(path):
    if not path.is_file():
        return [], None
    rows = []
    with path.open("rb") as stream:
        for line in stream:
            if not line.strip():
                continue
            try:
                rows.append(decode_record(line))
            except json.JSONDecodeError:
                if line.endswith(b"\n"):
                    raise
                return rows, f"Last JSON record is incomplete ({len(line)} bytes)"
    return rows, None


def departure_details(event, rows, location):
    if not event:
        return None
    result = dict(event)
    physical = location.at(dict(truth_xy_yaw=[event["x_m"], event["y_m"], event["yaw_rad"]],
                                sequence=event["sequence"], simulation_time_s=event["simulation_time_s"]))
    result.update(segment=physical["segment"], turn=physical["turn"])
    source = event.get("previous_command", {}).get("sequence")
    if source is None:
        # Historical zero-delay reports may lack an explicit applied source.
        preceding = next((r for r in reversed(rows) if r["simulation_time_s"] < event["simulation_time_s"] - 1e-9), None)
    else:
        preceding = next((r for r in rows if r["sequence"] == source), None)
    if preceding:
        result["preceding_control"] = dict(sequence=preceding["sequence"], command=preceding["command"],
            decision=preceding["policy"].get("reason"), path_mode=preceding["policy"].get("path_mode"),
            matched=preceding["detector_matched"], fresh=preceding.get("input_fresh"),
            cone_observations=len(preceding["observations"]), odometry=preceding["vo"].get("reason"))
    return result


def summarize(folder, index_row=None):
    index_row = index_row or {}
    settings = read_object(folder / "setup.json").get("settings", {})
    report = read_object(folder / "verification.json")
    recorded, read_issue = read_frames(folder / "frames.jsonl")
    if not (settings or report or recorded):
        raise ValueError(f"{folder}: no setup, verification or frames")
    trial = report.get("speed_trial") or {}
    n = trial.get("scored_frames", report.get("frames", len(recorded)))
    if not 0 <= n <= len(recorded):
        raise ValueError(f"{folder}: verifier scored {n} captures out of {len(recorded)} archived rows")
    rows = recorded[:n]
    course = settings.get("course", report.get("course", index_row.get("course", "bend")))
    mode = settings.get("odometry", report.get("odometry_mode", rows[0].get("odometry_mode", "vo") if rows else None))
    location = CourseLocation(course)
    reasons = [stop_causes(row, mode) for row in rows]
    stops = episodes(rows, reasons, location)
    first_drive = next((r["sequence"] for r in rows if r["command"]["speed_m_per_s"] > 0), None)
    first_stop = next((e for e in stops if first_drive is not None and e["start"]["sequence"] > first_drive), None)
    completion = report.get("course_completion") or {}
    return dict(
        run=folder.name, camera=settings.get("camera_model", report.get("camera_model", index_row.get("camera", "generic"))),
        course=course, plant=settings.get("plant"), odometry=mode, target_hz=settings.get("fps", report.get("target_hz")),
        target_m_per_s=settings.get("speed_m_per_s"), adaptive=settings.get("adaptive"),
        requested_frames=settings.get("frames"), recorded_frames=len(recorded), analysis_frames=n, archive_issue=read_issue,
        verified=report.get("passed"), outcome=report.get("trial_outcome"), verifier_error=report.get("error"),
        failed_checks=[k for k, value in report.get("checks", {}).items() if value is False] if "checks" in report else None,
        rig=camera_configuration(rows), timing=timing_summary(recorded), tracking=tracking_summary(rows, location, mode, report),
        detector_matched_frames=sum(r["detector_matched"] for r in rows),
        detector_empty_frames=sum(r["detector_matched"] and r.get("detections") == 0 for r in rows),
        fresh_input_frames=sum(r["input_fresh"] is True for r in rows if "input_fresh" in r) if any("input_fresh" in r for r in rows) else None,
        freshness_field_frames=sum("input_fresh" in r for r in rows),
        stopped_frames=sum(value is not None for value in reasons), stop_episodes=stops,
        first_stop_after_driving_sequence=first_stop["start"]["sequence"] if first_stop else None,
        geometry=dict(progress_m=report.get("course_progress_m"), distance_m=report.get("distance_travelled_m"),
                      rms_center_offset_m=report.get("rms_center_offset_m"), max_center_offset_m=report.get("max_center_offset_m"),
                      min_lane_margin_m=report.get("min_body_to_boundary_margin_m"),
                      min_cone_clearance_m=report.get("min_body_to_cone_clearance_m"),
                      swept_clearance_checked=bool(trial), lap=completion.get("lap_crossing"),
                      exit_gate=exit_gate(location.course, completion), peak_speed_m_per_s=trial.get("peak_speed_m_per_s"),
                      first_departure=departure_details(trial.get("first_departure"), rows, location),
                      first_boundary_exit=trial.get("first_boundary_exit"),
                      first_cone_contact=trial.get("first_cone_contact")),
    )


def build_summary(folders, index_rows=None):
    index_rows = index_rows or {}
    return dict(schema_version=1, definitions=dict(
        scopes="Timing uses the entire recording; tracking, detector and stop metrics use the verifier's scored prefix, or all rows if absent. First capture is outside the delta denominator.",
        rates="(N−1) / elapsed host-monotonic seconds, for complete strictly increasing event timestamps. control_socket_send measures issued commands. control_freshness_check uses acquisition + command_age and precedes socket send. intervals_over_30hz_period counts adjacent observed positive event intervals strictly longer than 1/30 second. It measures individual deadlines, with no imposed pass tolerance.",
        latency="Milliseconds. Median and p95 linearly interpolate sorted finite nonnegative samples, including startup. n counts samples and invalid counts bad observed values. Null indicates unavailable data. Concurrent stages overlap.",
        latency_events=TIMING, detector_age="Acquisition to detector completion", command_age="Acquisition to driver freshness check before issuing the command",
        tracker_reported_update="Internal odometry wrapper elapsed time from vo.elapsed_ms, available on historical drives.",
        odometry="Tracking loss is a consecutive run of invalid deltas after the first valid delta. Invalid reasons include re-anchors. A null gravity estimate means the native tracker did not provide a vector at that capture.",
        locations="Survey station in metres, wrapped on a circuit. Segment is one-based. Left-of-center is positive. Course truth is used only in this offline report.",
        stops="Episodes group consecutive zero-speed commands with the same observed causes. Policy causes name the logged decision. Concurrent detector/odometry interlocks are retained. A missing path alone does not establish a tracking loss.",
        geometry="Geometry and drift come from verification.json. On limited circuit trials the first departure is the first observed vehicle footprint boundary exit or cone flange contact before the first lap; margins include conservative between-sample allowances. Otherwise margins describe the evaluator's captured footprint checks.",
    ), runs=[summarize(folder, index_rows.get(folder)) for folder in folders])


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directories", nargs="*", type=Path, help="archived autonomy run directories")
    parser.add_argument("--index", type=Path, action="append", default=[], help="run index from compare_camera_courses.py (repeatable)")
    parser.add_argument("--runs-root", type=Path, default=Path(__file__).resolve().parents[1]/".local/runs",
                        help="parent of run IDs in --index")
    parser.add_argument("--output", type=Path, help="write comparison JSON here (default stdout)")
    args = parser.parse_args(argv)
    folders = list(args.directories)
    retry_links, index_rows = {}, {}
    for index in args.index:
        for row in decode_record(index.read_text()):
            current = args.runs_root / row["run"]
            index_rows[current.resolve()] = row
            failed_start = row.get("startup_timeout")
            if failed_start and failed_start != row["run"]:
                earlier = args.runs_root / failed_start
                index_rows[earlier.resolve()] = row
                folders.append(earlier)
                retry_links[earlier.resolve()] = dict(retried_as=current.name)
                retry_links[current.resolve()] = dict(retry_of=earlier.name)
            folders.append(current)
    if not folders:
        parser.error("provide archived directories or --index")
    # A recovery index and the original index can both point to the same launch.
    folders = list(dict.fromkeys(folder.resolve() for folder in folders))
    summary = build_summary(folders, index_rows)
    for folder, run in zip(folders, summary["runs"]):
        run.update(retry_links.get(folder, {}))
    result = json.dumps(summary, indent=2, allow_nan=False) + "\n"
    if args.output:
        args.output.write_text(result)
    else:
        sys.stdout.write(result)


if __name__ == "__main__":
    main()
