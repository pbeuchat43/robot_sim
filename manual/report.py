# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Measure independent sensor, estimator and local drawing cadences from host-clock events."""
from collections import Counter, defaultdict
import json
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "autonomy"))
from recorded_schema import decode_record


def rows(folder, name):
    path = folder / (name + ".jsonl")
    if not path.exists():
        return []
    with path.open() as stream:
        # A signal during the final write can leave an incomplete last record.
        return [decode_record(line) for line in stream if line.endswith("\n")]


def milliseconds(values):
    values = sorted(v / 1e6 for v in values)
    if not values:
        return None
    def quantile(q):
        pos = (len(values) - 1) * q
        lo = int(pos)
        return round(values[lo] + (pos - lo) * (values[math.ceil(pos)] - values[lo]), 3)
    return dict(median=quantile(.5), p95=quantile(.95), max=round(values[-1], 3))


def cadence(groups, field):
    intervals = []
    for group in groups:
        intervals.extend(b[field] - a[field] for a, b in zip(group, group[1:]))
    return dict(intervals=len(intervals), hz=round(1e9 * len(intervals) / sum(intervals), 3)
                if intervals and min(intervals) > 0 else None, interval_ms=milliseconds(intervals))


def ground_interval(start, end):
    """Both exposures belong to uninterrupted ground motion, including braking before a lift."""
    return (start.get("manual_reset_epoch", 0) == end.get("manual_reset_epoch", 0)
            and start.get("pickup_phase") in (None, "brake") and end.get("pickup_phase") in (None, "brake")
            and (start.get("pickup_id", 0) == end.get("pickup_id", 0) or end.get("pickup_phase") == "brake"))


def summarize(folder, fps):
    renders, events, draws = (rows(folder, name) for name in ("render", "perception", "display"))
    result = dict(requested_fps=fps, captures=len(renders), capture=cadence([renders], "acquisition_ns"),
                  stage={}, display={}, moving_demo_observed=False)
    if renders:
        a, b = renders[0], renders[-1]
        span = (b["acquisition_ns"] - a["acquisition_ns"]) / 1e9
        sim_span = b["simulation_time_s"] - a["simulation_time_s"]
        distance = sum(math.hypot(q["x_m"]-p["x_m"], q["y_m"]-p["y_m"])
                       for p, q in zip(renders, renders[1:])
                       if ground_interval(p, q))
        steering = max(abs(r["steering_rad"]) for r in renders)
        result.update(real_time_factor=sim_span / span if span else None, distance_m=distance,
                      peak_abs_steering_rad=steering, moving_demo_observed=distance > .25 and steering > .01)
    inputs = {r["sequence"]: r["acquisition_ns"] for r in renders}
    stage = result["stage"]
    for name in ("camera", "raw", "filtered"):
        packets = renders if name == "camera" else [e for e in events if e["event"] == name]
        if not packets:
            continue
        ready = "camera_ready_ns" if name == "camera" else "ready_ns"
        valid = [p for p in packets if p.get("status", "ok") == "ok"]
        stage[name] = dict(total=len(packets), valid=len(valid), cadence=cadence([valid], ready),
                           source_mismatches=sum(inputs.get(p["sequence"]) != p["acquisition_ns"] for p in packets),
                           status=dict(Counter(p.get("status", "ok") for p in packets)),
                           acquisition_to_ready_ms=milliseconds(p[ready] - p["acquisition_ns"] for p in valid))
        if name == "raw":
            stage[name]["exact"] = sum(p.get("exact") is True for p in packets)
        if name == "filtered":
            stage[name]["raw_to_filtered_ms"] = milliseconds(p[ready] - p["raw_ready_ns"] for p in valid)
            stage[name]["vio_backends"] = dict(Counter(p.get("vio_backend") for p in valid))
            stage[name]["nonempty"] = sum(p["point_count"] > 0 for p in valid)
    for name in ("camera", "raw", "filtered", "track", "external"):
        painted = [d for d in draws if d["view"] == name]
        data = [d for d in painted if d.get("status", "ok") == "ok"]
        groups = defaultdict(list)
        for d in data:
            groups[d["view_epoch"]].append(d)
        if painted:
            result["display"][name] = dict(frames=len(data), cadence=cadence(groups.values(), "drawn_ns"),
                status=dict(Counter(d.get("status", "ok") for d in painted)),
                acquisition_to_draw_ms=milliseconds(d["drawn_ns"] - d["acquisition_ns"] for d in data),
                source_mismatches=sum(inputs.get(d["sequence"]) != d["acquisition_ns"] for d in data))
            if name in ("raw", "filtered"):
                result["display"][name]["nonempty"] = sum(d.get("points", 0) > 0 for d in data)
    return result


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", type=Path)
    args = parser.parse_args()
    fps = json.loads((args.session / "setup.json").read_text())["settings"]["fps"]
    print(json.dumps(summarize(args.session, fps), indent=2))
