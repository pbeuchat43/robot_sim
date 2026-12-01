#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Join D455 forward replay delivery observations by exposure and check archived native gap evidence."""
import argparse
from collections import Counter, defaultdict
from decimal import Decimal
import hashlib
from itertools import groupby
import json
from pathlib import Path
import re
from statistics import median

from recorded_schema import decode_record

from stereo_recording import read_pair


def sha(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def distribution(values):
    if not values:
        return None
    return {name: round(fn(values), 3) for name, fn in (("min", min), ("median", median), ("max", max))}


def archived(path):
    report = decode_record(path.read_text())
    rows = report["captures"]
    gaps = [list(group) for missing, group in groupby(rows, key=lambda r: r["reason"] == "estimate_timeout")
            if missing]
    log = path.with_name(path.name + ".ros") / "launch.log"
    warnings = re.findall(r"\[WARN\] \[([\d.]+)\] .*?Delta between current and previous frame \[([\d.]+) ms\]",
                          log.read_text())
    lags = []
    # No preceding native callback exists for the first missing exposure.
    if [r["sequence"] for r in gaps[0]] != [1]:
        raise ValueError("unexpected initial gap in the archived trial")
    for group, (wall, delta) in zip(gaps[1:], warnings, strict=True):
        predecessor = rows[group[0]["sequence"] - 2]
        successor = rows[group[-1]["sequence"]]
        expected_ms = (successor["exposure_ns"] - predecessor["exposure_ns"]) / 1e6
        if abs(expected_ms - float(delta)) > 0.001:
            raise ValueError("archived exposure-time jump differs from native warning")
        # Warning wall time identifies the exact successor. The independently
        # logged native frame delta uses acquisition time.
        lag = (int(Decimal(wall) * 10**9) - successor["ros_header_ns"]) / 1e6
        if not 0 <= lag < 1000 / 60:
            raise ValueError("warning time is ambiguous between consecutive source exposures")
        lags.append(lag)
    anchor_predecessors = Counter(rows[i - 1]["reason"] if i else "first"
                                  for i, row in enumerate(rows) if row["reason"] == "initializing")
    examples = (1, 2, 3, 14, 15, 16, 17, 18, 110, 111, 112, 113, 114, 115, 116, 117, 118)
    return dict(
        report_sha256=sha(path), launch_log_sha256=sha(log), input_sha256=report["input_sha256"],
        reasons=report["summary"]["reasons"], post_start_missing=sum(map(len, gaps[1:])),
        matching_native_gap_warnings=len(warnings), warning_time_after_successor_exposure_ms=distribution(lags),
        accepted_tracking_epochs=len({r["tracking_epoch"] for r in rows if r["tracking_epoch"]}),
        original_anchor_predecessors=dict(anchor_predecessors),
        examples={seq: rows[seq - 1]["reason"] for seq in examples},
        limitation="Original report did not record individual eye callbacks or the rejected estimate/status pair.")


def native_callbacks(log, stamp_to_sequence):
    seen = defaultdict(set)
    pattern = r"VO_TRACE (eye|pair|track) (\d+) (\d+)(?: (\d+))?"
    for kind, stamp, value, initialized in re.findall(pattern, log.read_text()):
        seq = stamp_to_sequence[int(stamp)]
        if kind == "eye":
            kind = ("left" if value == "0" else "right") + ("_before_init" if initialized == "0" else "")
        elif kind == "pair" and value != "2":
            raise ValueError(f"non-stereo native callback at {seq}")
        elif kind == "track" and value != "1":
            kind = "failed_track"
        if seq in seen[kind]:
            raise ValueError(f"duplicate {kind} callback at {seq}")
        seen[kind].add(seq)
    return seen


def outcome(reason, decision, estimate, paired):
    if reason == "estimate_timeout":
        if not paired:
            return "timeout_without_native_pair"
        if not estimate:
            return "timeout_without_adapter_estimate"
        if estimate[1] > decision["deadline_ns"]:
            return "estimate_published_after_deadline"
        return "timeout_despite_by_deadline_estimate"
    state = decision["health"]
    epoch = decision["candidate_epoch"]
    if (reason == (state or {}).get("reason") and epoch is not None
            and state["epoch"] > epoch and state["observed_ns"] >= decision["candidate_published_ns"]):
        return "consumer_rejected_candidate_after_health_epoch_advanced"
    return reason


def inspect_trace(rows, clock_offset, seen, events, source):
    durations = defaultdict(list)
    outcomes = Counter()
    rejections = Counter()
    epochs = set()
    examples = {}
    sample = {1, 2}
    missing_seen = 0
    for row in rows:
        seq, stamp = row["sequence"], str(row["ros_header_ns"])
        source_stamp, eyes = source[seq]
        if source_stamp != row["exposure_ns"] or int(stamp) != row["ros_midpoint_ns"] + clock_offset:
            raise ValueError(f"source or ROS exposure differs at {seq}")
        for side in ("left", "right"):
            if tuple(events[side][stamp][1:]) != eyes[side]:
                raise ValueError(f"published {side} image differs at {seq}")
        if events["capture"][stamp][1:] != [seq, seq]:
            raise ValueError(f"DDS stereo capture identity differs at {seq}")
        decision = events["decision"][stamp]
        acquired = row["replay_acquisition_ns"]
        if (decision["sequence"] != seq or decision["reason"] != row["reason"]
                or decision["deadline_ns"] != acquired + 400_000_000):
            raise ValueError(f"consumer decision or deadline differs at {seq}")
        estimate = events["estimate"].get(stamp)
        pose = events["native_pose"].get(stamp)
        if estimate:
            if estimate[3] != seq:
                raise ValueError(f"adapter associated a different capture at {seq}")
            durations["adapter_publish_age_ms"].append((estimate[1] - acquired) / 1e6)
            epochs.add(estimate[2])
        if pose:
            durations["native_pose_receipt_age_ms"].append((pose - acquired) / 1e6)
        paired = seq in seen["pair"]
        category = outcome(row["reason"], decision, estimate, paired)
        entered_age = (decision["entered_ns"] - acquired) / 1e6
        durations["consumer_entry_age_ms"].append(entered_age)
        durations["right_minus_left_publish_return_ms"].append((events["right"][stamp][0] - events["left"][stamp][0]) / 1e6)
        if row["reason"] == "estimate_timeout":
            if missing_seen < 2:
                sample.update(range(seq - 1, seq + 4))
            missing_seen += 1
            durations["timeout_return_minus_deadline_ms"].append((decision["returned_ns"] - decision["deadline_ns"]) / 1e6)
        if category == "consumer_rejected_candidate_after_health_epoch_advanced":
            if not rejections:
                sample.update(range(seq - 1, seq + 4))
            rejections[row["reason"]] += 1
        outcomes[category] += 1
        examples[seq] = dict(seq=seq, left=seq in seen["left"], right=seq in seen["right"], sync=paired,
                             native_pose=bool(pose), atomic_estimate=bool(estimate),
                             candidate_epoch=decision["candidate_epoch"],
                             public_health_epoch=(decision["health"] or {}).get("epoch"),
                             entered_ms=round(entered_age, 3), outcome=category)
    last = events["adapter_health"][-1]
    return dict(
        counts={name: len(values) for name, values in events.items()}, verified_source_eye_payloads=2 * len(rows),
        verified_source_to_ros_stamps=len(rows), consumer_outcomes=dict(outcomes), rejected_health_reasons=dict(rejections),
        adapter_association_epochs=len(epochs), final_adapter_health={k: last[k] for k in ("estimates", "unmatched", "rejected", "pending")},
        examples=[examples[i] for i in sorted(sample & examples.keys())],
        **{name: distribution(values) for name, values in durations.items()})


def inspect(path, source):
    report = decode_record(path.read_text())
    identity, rows = report["identity"], report["captures"]
    manifest = identity["build_manifest"]
    stamp_to_sequence = {row["ros_header_ns"]: row["sequence"] for row in rows}
    if len(stamp_to_sequence) != len(rows):
        raise ValueError("duplicate ROS exposure")
    folder = path.with_name(path.name + ".ros")
    log = folder / "launch.log"
    successful = {r["sequence"] for r in rows if (r.get("native_status") or {}).get("vo_state") == 1}
    result = dict(
        report_sha256=sha(path), launch_log_sha256=sha(log), input_sha256=report["input_sha256"], captures=len(rows),
        reasons=report["summary"]["reasons"], publisher_transport=identity.get("publisher_transport"),
        prefix_manifest_sha256=identity["configuration"]["backend_identity"], effective_preset_sha256=manifest["preset_sha256"],
        loaded_component_sha256=manifest.get("trace_component_sha256", manifest["library_sha256"]),
        native_success_statuses=len(successful))
    seen = native_callbacks(log, stamp_to_sequence)
    if not seen:
        return result
    result.update(
        native_callbacks={k: len(v) for k, v in seen.items()},
        paired_eyes_without_sync=len((seen["left"] & seen["right"]) - seen["pair"]),
        sync_without_track=len(seen["pair"] - seen["track"] - seen["failed_track"]),
        track_success_vs_native_status_disagreements=len(seen["track"] ^ successful))
    trace = folder / "delivery-trace.json"
    if trace.exists():
        events = decode_record(trace.read_text())
        pose_sequences = {stamp_to_sequence[int(stamp)] for stamp in events["native_pose"]}
        estimate_sequences = {stamp_to_sequence[int(stamp)] for stamp in events["estimate"]}
        result["track_success_vs_pose_disagreements"] = len(seen["track"] ^ pose_sequences)
        result["pose_vs_adapter_estimate_disagreements"] = len(pose_sequences ^ estimate_sequences)
        result.update(inspect_trace(rows, identity["unix_offset_ns"], seen, events, source))
        result["raw_trace_sha256"] = sha(trace)
    return result


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("recording", type=Path)
    cli.add_argument("archive", type=Path)
    cli.add_argument("output", type=Path)
    cli.add_argument("trials", type=Path, help="directory written by run_vo_delivery_trials.sh")
    args = cli.parse_args()
    original = archived(args.archive)
    source = {}
    with (args.recording / "frames.jsonl").open() as stream:
        for line in stream:
            row = decode_record(line)
            seq = row["sequence"]
            left, right = read_pair(args.recording / "stereo", seq, width=640, height=480)
            eyes = {side: (pixels.nbytes, hashlib.sha256(pixels).hexdigest())
                    for side, pixels in (("left", left), ("right", right))}
            source[seq] = row["stereo_timestamp_ns"], eyes
    full = ("split-final", "shared-final", "shared-uninstrumented")
    short = ("segment-524288", "segment-134217728")
    runs = {name: inspect(args.trials / (name + ".json"), source) for name in full + short}
    if any(runs[name]["input_sha256"] != original["input_sha256"] for name in full):
        raise ValueError("full replay inputs differ from the archive")
    if runs[short[0]]["input_sha256"] != runs[short[1]]["input_sha256"]:
        raise ValueError("segment controls used different input")
    for name, expected_length in [(k, len(source)) for k in full] + [(k, 160) for k in short]:
        if runs[name]["captures"] != expected_length:
            raise ValueError("unexpected replay length in " + name)
    profile = Path(__file__).resolve().parents[2] / "rgbd_camera/tools/fastdds_local_frames.xml"
    manifest = json.loads((args.trials / "split-final.json.ros/odometry-build.json").read_text())
    versions = dict(wrapper=manifest["upstream"]["wrapper_commit"], cuvslam=manifest["upstream"]["cuvslam_commit"],
                    cuvslam_library_sha256=manifest["sdk_sha256"], delivery_probe_patch_sha256=manifest["trace_patch_sha256"],
                    estimator_dds_profile=str(profile.relative_to(profile.parents[2])), estimator_profile_sha256=sha(profile))
    conditions = dict(
        transport="rmw_fastrtps_cpp 8.4.4 and Fast DDS 2.14.7, ROS Jazzy workstation",
        image="640x480 mono8 per eye at 30 Hz, 307200 bytes each, left and right published consecutively",
        consumer_deadline_ns=400_000_000, estimator_profile="SHM only, 134217728 byte segment, 8388608 byte message limit",
        full_runs="1020 forward captures, split-final publisher used DDS built-ins, both shared publishers used the estimator profile",
        segment_controls="First 160 original forward captures, publisher SHM only, 65500 byte message limit, segment size is the only XML change",
        historical_transport="Archived invocation omitted camera-side profile launcher. Effective publisher environment was not saved.",
        historical_attribution="All 159 post-start timeout captures are skipped native frame times. Missing-eye and health-epoch causes were directly observed on the split replay.",
        possible_increments=len(source) - 1)
    args.output.write_text(json.dumps(dict(recording=args.recording.name, conditions=conditions, versions=versions,
                                          archived=original, runs=runs), indent=2) + "\n")


if __name__ == "__main__":
    main()
