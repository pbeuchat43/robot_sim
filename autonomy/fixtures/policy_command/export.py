# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Export a contiguous drive prefix for CPU-only command replay from its recorded logs."""
import argparse
import gzip
import hashlib
from itertools import islice
import json
import math
from pathlib import Path
import tomllib


def recorded_frame(row, profile_limit_ns):
    decision, pan = row["policy"], row["pan"]
    motion = row.get("motion_used", row["vo"])
    age = round(row["command_age_ms"] * 1e6)
    limit = motion.get("max_frame_age_ns", profile_limit_ns) if row["detector_matched"] else None
    if row["input_fresh"] != (limit is not None and age <= limit):
        raise ValueError(f"Recorded detector freshness disagrees at capture {row['sequence']}")
    if row["detector_matched"] and not row["input_fresh"]:
        raise ValueError("A matched result that expires during processing needs intermediate age samples")
    command = row["command"]
    return dict(sequence=row["sequence"], observations=row["observations"],
                delta=motion["delta"] if motion["valid"] else None, dt_s=decision["control_dt_s"],
                command_age_ns=age, max_age_ns=limit, estimated_pan_rad=pan["estimated_angle_rad"],
                expected=dict(path_mode=decision["path_mode"], state=decision["state"],
                              reason=decision["reason"], path=decision["path"],
                              gate_track_ids=[sorted(gate) for gate in decision["gate_track_ids"]],
                              boundary_track_ids=decision.get("boundary_track_ids", []),
                              remembered_width_m=decision["remembered_width_m"],
                              pan_mode=pan["mode"], search_phase=pan["search_phase"], fresh=row["input_fresh"],
                              command={k: command[k] for k in ("sequence", "speed_m_s", "steering_rad", "pan_command")}))


def export(run, output, profile_output, count):
    setup = json.loads((run / "setup.json").read_text())
    profile_bytes = (run / "policy_parameters.toml").read_bytes()
    digest = hashlib.sha256(profile_bytes).hexdigest()
    if digest != setup["policy_parameters_sha256"]:
        raise ValueError("Recorded parameter snapshot does not match setup.json")
    if setup["settings"]["auto_recover"] or setup["settings"]["policy_version"] != "current":
        raise ValueError("This fixture format covers the current planner with pickup recovery disabled")
    profile = tomllib.loads(profile_bytes.decode())
    if profile.get("continuation", {}).get("enabled", False):
        raise ValueError("This replay covers drives with previous-path continuation disabled")
    limit = round(profile["detector"]["max_frame_age_ms"] * 1e6)
    settings = setup["settings"]
    count = settings["frames"] if count is None else count
    frames_path = run / "frames.jsonl"
    with frames_path.open() as stream:
        rows = list(islice(map(json.loads, stream), count))
    if not rows or [row["sequence"] for row in rows] != list(range(1, count + 1)):
        raise ValueError("A complete prefix starting at capture 1 is required for stateful replay")
    rgb = rows[0]["camera_calibration"]["rgb"]
    trace = dict(source_run=run.name, frames_sha256=hashlib.sha256(frames_path.read_bytes()).hexdigest(),
                 policy_parameters_sha256=digest, policy_sha256=setup["policy_sha256"],
                 settings={k: settings[k] for k in ("camera_model", "pan_rule", "odometry", "offset_mode",
                                                    "speed_m_s", "adaptive", "fps", "course")},
                 rgb_half_fov_rad=math.atan(rgb["width"] / (2 * rgb["fx"])),
                 frames=[recorded_frame(row, limit) for row in rows])
    if output.parent != profile_output.parent:
        raise ValueError("Keep the parameter snapshot with the replay file")
    output.parent.mkdir(parents=True, exist_ok=True)
    profile_output.write_bytes(profile_bytes)
    payload = json.dumps(trace, allow_nan=False, separators=(",", ":")).encode()
    output.write_bytes(gzip.compress(payload, mtime=0))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--profile-output", type=Path, required=True)
    parser.add_argument("--frames", type=int)
    args = parser.parse_args()
    export(args.run, args.output, args.profile_output, args.frames)
