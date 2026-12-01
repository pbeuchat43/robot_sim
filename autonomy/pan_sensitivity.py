#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Replay recorded pan targets, varying physical shaft speed/onset only. No closed-loop resimulation."""
import argparse
import json
import math
from pathlib import Path

from recorded_schema import decode_record

from imu import NS, profile
from motion_filter import gyro_turn
from pan_servo import PanServo

ROOT = Path(__file__).resolve().parents[1]
SETTINGS = ((5.,115.), (15.,115.), (0.,100.), (15.,100.))


def replay_mismatch(rows, extra_delay_ms, physical_rpm, gyro_hz, gyro_batches):
    nominal = PanServo()
    physical = PanServo(physical_rpm*math.tau/60.)
    stamps = []
    for i,row in enumerate(rows,1):
        capture, applied = row["stereo_timestamp_ns"], row["apply_stereo_ns"]
        if row["sequence"] != i or (stamps and capture <= stamps[-1]) or applied < capture:
            raise ValueError("Invalid pan truth capture or application timestamp")
        stamps.append(capture)
        nominal.submit(applied, row["pan_command"])
        physical.submit(applied+round(NS*extra_delay_ms/1000.), row["pan_command"])

    def signed_error(stamp):
        return math.degrees(physical.angle_at(stamp)-nominal.angle_at(stamp))

    for stamp,row in zip(stamps,rows):
        if abs(nominal.angle_at(stamp)-row["pan_angle_rad"]) > 1e-8:
            raise ValueError("Nominal servo replay did not reproduce recorded capture angle")
    angles = [abs(signed_error(stamp)) for stamp in stamps]
    rates, screen_turns = [], []
    previous = gyro_batches[0][-1]  # last native gyro sample in stationary preroll
    previous_error = signed_error(previous)
    for start,end,batch in zip(stamps[:-1],stamps[1:],gyro_batches[1:],strict=True):
        samples = []
        for stamp in batch:
            error = signed_error(stamp)
            rate = (error-previous_error)*NS/(stamp-previous)
            rates.append(abs(rate))
            samples.append(dict(timestamp_ns=stamp,angular_velocity_rad_per_s=(0.,0.,math.radians(rate))))
            previous, previous_error = stamp, error
        turn = gyro_turn(samples,(0.,0.,1.),start,end,2.5*NS/gyro_hz)
        if turn is None:
            raise ValueError("Recorded native gyro timestamps are invalid for the motion screen")
        screen_turns.append(abs(math.degrees(turn)))
    return angles,rates,screen_turns


def statistics(angles,rates,turns):
    def p95(values):
        ordered = sorted(values)
        return ordered[math.ceil(.95*len(values))-1]
    maximum = max(angles)
    return dict(captures=len(angles), gyro_intervals=len(rates), p95_angle_deg=p95(angles),
                max_angle_deg=maximum, fraction_angle_over_2_deg=sum(a>2. for a in angles)/len(angles),
                # Chord error at a fixed two-metre horizontal radius about the shaft.
                max_cone_displacement_at_2m_m=4.*math.sin(math.radians(maximum)/2),
                p95_pan_gyro_residual_deg_per_s=p95(rates), max_pan_gyro_residual_deg_per_s=max(rates),
                fraction_gyro_over_stillness_threshold=sum(r>math.degrees(.17) for r in rates)/len(rates),
                p95_motion_screen_turn_error_deg=p95(turns), max_motion_screen_turn_error_deg=max(turns))


def score(manifests):
    by_setting = {(delay,rpm):[] for delay,rpm in SETTINGS}
    runs = []
    for manifest in sorted(manifests):
        record = decode_record(manifest.read_text())
        if record.get("rule") in (None,"fixed"):
            continue
        folder = ROOT / record["run"]
        config = decode_record((folder/"setup.json").read_text())["settings"]
        hz = profile(config.get("imu_profile"),config["camera_model"])["rate_hz"]
        rows = [decode_record(line) for line in (folder/"pan-truth.jsonl").read_text().splitlines()]
        if len(rows) != config["frames"]:
            raise ValueError(f"Incomplete capture file for {manifest.stem}")
        gyro_batches = []
        with (folder/"frames.jsonl").open() as frames:
            for line,row in zip(frames,rows,strict=True):
                frame = decode_record(line)
                if (frame["sequence"] != row["sequence"]
                        or frame["stereo_timestamp_ns"] != row["stereo_timestamp_ns"]):
                    raise ValueError("Pan truth and sensor frame identities differ")
                gyro_batches.append([s["timestamp_ns"] for s in frame["imu_samples"]])
        runs.append(dict(name=manifest.stem, run=record["run"], gyro_hz=hz, fps=config["fps"], captures=len(rows),
                         nominal_command_delay_ms=config["command_delay_ms"]))
        for setting, series in by_setting.items():
            series.append(replay_mismatch(rows,*setting,hz,gyro_batches))
    if not runs:
        raise ValueError("No completed active pan manifests")
    variants = []
    for (delay,rpm),groups in by_setting.items():
        angles,rates,turns = zip(*groups)
        values = statistics([a for group in angles for a in group], [r for group in rates for r in group],
                            [t for group in turns for t in group])
        variants.append(dict(extra_onset_ms=delay, physical_rpm=rpm, **values))
    timing = ("Each counterfactual uses the recorded application time for the nominal estimator and "
              "adds the indicated delay to the physical servo only.")
    if all(r["nominal_command_delay_ms"] == 0. and r["fps"] == 30 for r in runs):
        timing += (" The ranked trials apply each new target at its source exposure (0 ms nominal delay). "
                   "At 30 Hz the 75 deg/s policy slew limits changes to 2.5 deg per frame, giving 33.3 ms until "
                   "the next exposure. Settling within that interval explains zero capture-angle error in these "
                   "perturbations. Different physical latency phases, backlash or settling could change this result.")
    return dict(method="Offline command replay at recorded capture times and native gyro cadence. "
                "Nominal 115 RPM, nominal time of application, same controls in every counterfactual. "
                "Errors describe the camera extrinsic and the residual joint-only gyro term about the pan axis. "
                "Motion-screen turn error uses the production gyro_turn integration at the recorded native sample "
                "timestamps (partial first sample, latest sample held to exposure) for each capture interval.",
                timing=timing,
                percentile="Nearest rank, pooled by sample across the listed runs, including stationary intervals.",
                runs=runs, variants=variants)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("study", type=Path, help="directory of run_pan_trials manifests")
    p.add_argument("--output", type=Path)
    args = p.parse_args()
    result = json.dumps(score(args.study.glob("*.json")), indent=2)+"\n"
    if args.output:
        args.output.write_text(result)
    else:
        print(result,end="")
