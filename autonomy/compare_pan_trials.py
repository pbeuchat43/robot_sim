"""Score matched pan drives using the independent route verdict and distance-balanced visibility."""
import argparse
from collections import Counter, defaultdict
import json
import math
from pathlib import Path
from statistics import mean

from recorded_schema import decode_record

from audit_pan import renderer_angle_error
from pan_servo import recorded_pan_enabled
from run_pan_trials import ROOT


def summarize(record):
    folder = ROOT / record["run"]
    setup = decode_record((folder/"setup.json").read_text())
    config = setup["settings"]
    report = decode_record((folder/"verification.json").read_text())
    checks = report["checks"]
    if not all(checks[k] for k in ("complete", "odometry_inputs", "command_timing")):
        raise ValueError(f"{folder}: incomplete or unverified sensor/actuation data: {report.get('odometry_input_evidence')}")
    if not all(checks.get(k, True) for k in ("actuator_replay", "motion_from_commands")):
        raise ValueError(f"{folder}: failed wheel actuator replay")
    truth_path = folder/"pan-truth.jsonl"
    truth = [decode_record(l) for l in truth_path.read_text().splitlines()] if truth_path.exists() else []
    if config["pan_rule"] != record["rule"] or (bool(truth) != recorded_pan_enabled(config)):
        raise ValueError(f"{folder}: pan mode differs from the recorded trial")
    if truth and len(truth) != config["frames"]:
        raise ValueError(f"{folder}: missing pan truth")
    previous = None
    previous_angle = travel = pan_travel = moving_pan_travel = peak = 0.
    next_mark = .125
    samples = []
    modes, motion = Counter(), Counter()
    max_pan_error = 0.
    moving_before = False
    stopped_since = first_sustained_stop = None
    search_segment = []
    longest_search = []
    with (folder/"frames.jsonl").open() as stream:
        for idx, line in enumerate(stream):
            row = decode_record(line)
            x,y,heading = row["truth_xy_yaw"]
            rear = x-.16*math.cos(heading), y-.16*math.sin(heading)
            angle = row.get("pan",{}).get("estimated_angle_rad",0.)
            if truth:
                gt = truth[idx]
                max_pan_error = max(max_pan_error, renderer_angle_error(row, gt, round(config["command_delay_ms"]*1e6)))
            pan_travel += abs(angle-previous_angle)
            if abs(row["plant"]["speed_m_per_s"]) > .05:
                moving_pan_travel += abs(angle-previous_angle)
            peak = max(peak, abs(angle))
            modes[row.get("pan",{}).get("mode","fixed")] += 1
            motion[row["motion_used"]["source"]] += 1
            if (row.get("pan",{}).get("mode") == "search" and row["input_fresh"]
                    and abs(row["plant"]["speed_m_per_s"]) < 1e-8 and row["command"]["speed_m_per_s"] == 0.):
                search_segment.append((math.degrees(angle),len(row["observations"]),row["sequence"]))
            else:
                if len(search_segment)>len(longest_search):
                    longest_search = search_segment
                search_segment = []
            if previous is not None:
                travel += math.dist(rear, previous)
            if row["command"]["speed_m_per_s"] > 0.:
                moving_before = True
                stopped_since = None
            elif moving_before and first_sustained_stop is None:
                if stopped_since is None:
                    stopped_since = dict(sequence=idx+1, travel_m=travel, planner_reason=row["policy"]["reason"],
                                         motion_source=row["motion_used"]["source"], motion_reason=row["motion_used"]["reason"],
                                         fresh=row["input_fresh"], observed_cones=len(row["observations"]))
                if idx+2-stopped_since["sequence"] >= math.ceil(config["fps"]*.5):
                    first_sustained_stop = stopped_since
            # Equal 25 cm travel bins omit parked tails and give each rule the same weight.
            while travel >= next_mark:
                usable = len(row["observations"]) if row["input_fresh"] else 0
                samples.append((row["detections"], usable, abs(math.degrees(angle))))
                next_mark += .25
            previous, previous_angle = rear, angle
    case = record["case"]
    clear = report["minimum_swept_body_to_cone_flange_m"]
    row_margin = min(v for k,v in report.items() if k in ("minimum_swept_row_margin_m",
                     "minimum_swept_divider_margin_m", "minimum_swept_outer_row_margin_m") and v is not None)
    if case == "hairpin":
        legal = any(v["end"]=="east" and v["legal_return"] for v in report["visits"])
    elif case in ("angled-start", "moderate-start"):
        legal = report["furthest_station_m"] >= 38.
    elif case == "one-row":
        legal = checks["reached_finish_gate"] and checks["real_bilateral_reacquired"]
    else:
        legal = checks["reached_finish_gate"] and checks["one_branch"] and checks["real_two_row_rejoin"]
    inside_lane = checks.get("inside_nominal_lane",True)
    longest_search = max((search_segment,longest_search),key=len)
    bins = defaultdict(list)
    for angle_deg,cones,_ in longest_search:
        bins[10*round(angle_deg/10)].append(cones)
    at_rest = dict(captures=len(longest_search),
                   start_sequence=longest_search[0][2] if longest_search else None,
                   end_sequence=longest_search[-1][2] if longest_search else None,
                   mean_planner_cones_by_10deg_bin={a:mean(bins[a]) for a in sorted(bins)})
    metrics = dict(**record, frames=report["frames"], traveled_m=travel, physical_section_pass=bool(legal and inside_lane and min(clear,row_margin)>0),
                   reached_section_objective=bool(legal), minimum_flange_clearance_m=clear, minimum_row_margin_m=row_margin,
                   course_verdict=report["passed"], failed_course_checks=[k for k,v in checks.items() if not v],
                   furthest_station_m=report.get("max_station_m",report.get("furthest_station_m")),
                   turn=report.get("visits"), unfinished_turn=report.get("unfinished_visit"),
                   outward_m=report.get("max_outward_m"), peak_abs_pan_deg=math.degrees(peak),
                   total_pan_travel_deg=math.degrees(pan_travel), peak_estimate_vs_renderer_deg=math.degrees(max_pan_error),
                   moving_pan_travel_deg=math.degrees(moving_pan_travel),
                   fresh_frames=report["fresh_results"], native_valid_increments=report["valid_motion_increments"],
                   motion_sources=motion, pan_modes=modes, first_half_second_stop=first_sustained_stop,
                   longest_stationary_search=at_rest)
    return metrics, samples


def compare(records):
    groups = defaultdict(list)
    common_inputs = {}
    identities = set()
    for record in records:
        identity = record["case"], record["rule"], record["repeat"]
        if identity in identities:
            raise ValueError(f"Duplicated trial {identity}")
        identities.add(identity)
        setup = decode_record((ROOT / record["run"] / "setup.json").read_text())
        settings = {k:v for k,v in setup["settings"].items() if k not in ("pan_rule","pan_enabled","timeout")}
        runtime = ("render_drive.py","drive.py","command_output.py","policy.py","pan_policy.py","pursuit_gaze.py","pan_servo.py","pan_imu.py","imu.py",
                   "odometry.py","motion_filter.py","plant.py","policy_parameters.py","command_timing.py","camera_setup.py")
        sources = {k:v for k,v in setup["source_sha256"].items() if not k.startswith("autonomy/") or Path(k).name in runtime}
        fingerprint = (settings, sources, setup.get("policy_parameters_sha256"), setup["isaac_version"], setup["engine"]["engine_sha256"],
                       setup["effective_imu_profile_sha256"], setup["spawn_base_xy_yaw"])
        if common_inputs.setdefault(record["case"],fingerprint) != fingerprint:
            raise ValueError(f"Driving inputs differ between matched {record['case']} trials")
        metrics, samples = summarize(record)
        groups[record["case"]].append((metrics,samples))
    results = []
    for drives in groups.values():
        count = min(len(samples) for _,samples in drives)
        for metrics,samples in drives:
            common = samples[:count]
            metrics.update(common_distance_bin_count=count,
                           driven_distance_bin_count=len(samples),
                           driven_mean_planner_cones=mean(x[1] for x in samples) if samples else None,
                           common_mean_detections=mean(x[0] for x in common) if count else None,
                           common_mean_planner_cones=mean(x[1] for x in common) if count else None,
                           common_mean_abs_pan_deg=mean(x[2] for x in common) if count else None)
            results.append(metrics)
    return results


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("batch", type=Path)
    p.add_argument("output", type=Path)
    args = p.parse_args()
    records = [decode_record(f.read_text()) for f in sorted(args.batch.glob("*.json"))]
    args.output.write_text(json.dumps(compare(records),indent=2,allow_nan=False)+"\n")
