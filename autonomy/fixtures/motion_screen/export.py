# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Extract two published screen replays from original Isaac frames.jsonl logs.

Run: python3 autonomy/fixtures/motion_screen/export.py .local/runs
Expected decisions are copied from the historical log. This tool never runs a policy.
"""
import argparse
import gzip
import hashlib
from itertools import islice
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from recorded_schema import decode_record


CASES = (
    ("backward_handoff", "autonomy-20261129T141039Z-nrhh6eri", 165),
    ("forward_handoff_and_dropout", "autonomy-20261129T150611Z-n5on1mh9", 448),
)


def select_fields(record, keys):
    return {key: record[key] for key in keys}


def export(run, last_capture, output):
    source_hash = hashlib.sha256()
    captures = []
    with (run / "frames.jsonl").open("rb") as stream:
        for sequence, line in enumerate(islice(stream, last_capture), start=1):
            source_hash.update(line)
            row = decode_record(line)
            if row["sequence"] != sequence:
                raise ValueError(f"Nonconsecutive sequence at {sequence}")
            if sequence == 1:
                calibration = select_fields(row["imu_calibration"], ("rate_hz", "base_from_imu"))
                period = row["policy"]["control_dt_s"]

            motion = row["motion_used"]
            fresh = (row["detector_matched"] and
                     0 <= motion["screening_start_ns"] - row["acquisition_ns"] <= motion["max_frame_age_ns"])
            if fresh != motion["fresh_cones"]:
                raise ValueError(f"Inconsistent detector freshness at capture {sequence}")
            native = select_fields(row["vo"], ("valid", "delta", "reason", "gravity_rig_m_per_s2"))
            if "native_tracker_restarted" in row["vo"]:
                native["native_tracker_restarted"] = row["vo"]["native_tracker_restarted"]
            # A fixed camera's native IMU axes already match the neutral mount.
            # A panning camera records separate, pan-compensated samples for the chassis screen.
            samples = row.get("chassis_imu_samples", row["imu_samples"])
            captures.append({
                "sequence": sequence,
                "exposure_ns": row["stereo_timestamp_ns"],
                "native": native,
                "gyro": [select_fields(s, ("timestamp_ns", "angular_velocity_rad_per_s")) for s in samples],
                "fresh_cones_xy_m": row["observations"] if fresh else [],
                "issued_command": select_fields(row["command"], ("speed_m_per_s", "steering_rad")),
                "reanchor": row["recovery"]["reset_state"],
                "expected": select_fields(motion, ("valid", "delta", "source", "reason", "rejection_rule",
                                                   "first_gravity_sequence", "latched", "bridge_steps",
                                                   "native_confirmations")),
            })
    if len(captures) != last_capture:
        raise ValueError(f"Expected {last_capture} captures from {run.name}")
    trace = dict(schema_version=2, run=run.name, source_prefix_sha256=source_hash.hexdigest(),
                 period_s=period, calibration=calibration, captures=captures)
    data = json.dumps(trace, separators=(",", ":"), allow_nan=False).encode() + b"\n"
    with output.open("wb") as raw, gzip.GzipFile(filename="", fileobj=raw, mode="wb", mtime=0) as stream:
        stream.write(data)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs_directory", type=Path)
    parser.add_argument("--output", type=Path, default=Path(__file__).resolve().parent)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    for name, run_name, last_capture in CASES:
        export(args.runs_directory / run_name, last_capture, args.output / (name + ".json.gz"))
