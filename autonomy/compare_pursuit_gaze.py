"""Compare next-exposure evidence at the wheel target and audit completed camera searches."""
import argparse
from collections import Counter, defaultdict
from itertools import pairwise
import json
import math
from pathlib import Path
from statistics import mean, median
import tomllib

from recorded_schema import current_profile_bytes, decode_record

from compare_pan_trials import compare
from policy_parameters import recorded_parameter_file
from run_pan_trials import ROOT


def target_axes(path, target):
    """Unit tangent at the recorded pursuit-circle intersection in chassis coordinates."""
    candidates = []
    for a, b in pairwise(path):
        dx, dy = b[0]-a[0], b[1]-a[1]
        length = math.hypot(dx, dy)
        if length == 0:
            continue
        tx, ty = dx/length, dy/length
        along = max(0., min(length, (target[0]-a[0])*tx + (target[1]-a[1])*ty))
        error = math.hypot(target[0]-a[0]-along*tx, target[1]-a[1]-along*ty)
        candidates.append((error, (tx, ty)))
    return min(candidates, key=lambda item: item[0])[1]


def in_previous_frame(xy, previous, current):
    """Scoring only. Transform the next observed point through the two surveyed vehicle poses."""
    x, y, yaw = current
    bx, by, byaw = previous
    dx, dy = xy
    wx = x-bx + math.cos(yaw)*dx - math.sin(yaw)*dy
    wy = y-by + math.sin(yaw)*dx + math.cos(yaw)*dy
    return math.cos(byaw)*wx + math.sin(byaw)*wy, -math.sin(byaw)*wx + math.cos(byaw)*wy


def evidence_bins(rows, wheelbase):
    """Average each quarter-metre of travel separately; stopped tails carry no extra weight."""
    bins = defaultdict(list)
    travel = 0.
    for before, after in pairwise(rows):
        old_pose, new_pose = before['truth_xy_yaw'], after['truth_xy_yaw']
        old_rear, new_rear = [(x-wheelbase/2*math.cos(yaw), y-wheelbase/2*math.sin(yaw))
                              for x, y, yaw in (old_pose, new_pose)]
        travel += math.dist(old_rear, new_rear)
        plan = before['policy']
        if (plan['path_mode'] != 'bilateral_delaunay' or not before['input_fresh']
                or before['command']['speed_m_per_s'] <= 0 or before['plant']['speed_m_per_s'] <= 0.05):
            continue
        target = plan['target']
        tx, ty = target_axes(plan['path'], target)
        left = right = 0
        for observed in after['observations'] if after['input_fresh'] else ():
            x, y = in_previous_frame(observed, old_pose, new_pose)
            dx, dy = x-target[0], y-target[1]
            along, lateral = tx*dx + ty*dy, tx*dy - ty*dx
            if abs(along) <= 0.55 and 0.10 <= abs(lateral) <= 1.1:
                left += lateral > 0
                right += lateral < 0
        bins[math.floor(travel/0.25)].append(bool(left and right))
    return {k: mean(v) for k, v in bins.items()}


def searches(rows, truth, limit, hold):
    """Check physical stop order and holds independently of the controller’s command/angle estimate."""
    episodes = []
    event = None
    for r, physical in zip(rows, truth, strict=True):
        pan = r['pan']
        phase = pan['search_phase']
        now = r['simulation_time_s']
        angle = physical['pan_angle_rad']
        stopped = r['command']['speed_m_per_s'] == 0 and r['command']['steering_rad'] == 0
        if phase in ('move', 'hold', 'recenter', 'parked'):
            if event is None:
                event = dict(start_frame=r['sequence'], start_s=now, extrema=[], hold_s=[],
                             parked_frame=None, moving_wheel_commands=0, reacquired_frame=None)
                hold_start = None
            if not stopped:
                event['moving_wheel_commands'] += 1
            if phase == 'hold' and hold_start is None:
                sign = 1 if len(event['extrema']) % 2 == 0 else -1
                if not math.isclose(angle, sign*limit, abs_tol=1e-7):
                    raise ValueError(f"Wrong physical stop at {r['sequence']}: {math.degrees(angle)} deg")
                hold_start = now
                event['extrema'].append(round(math.degrees(angle), 4))
            if hold_start is not None:
                if phase == 'hold' and abs(angle - math.radians(event['extrema'][-1])) > 1e-6:
                    raise ValueError("Camera moved away from an extreme during dwell")
                if phase != 'hold':
                    duration = now-hold_start
                    if duration + 1e-8 < hold:
                        raise ValueError(f"Short completed pan hold: {duration}")
                    event['hold_s'].append(round(duration, 6))
                    hold_start = None
            if phase == 'parked' and event['parked_frame'] is None:
                if abs(angle) > 1e-7:
                    raise ValueError("Parked camera away from center")
                event['parked_frame'] = r['sequence']
        elif event is not None:
            if r['input_fresh'] and r['policy']['state'] == 'driving':
                event['reacquired_frame'] = r['sequence']
                event['resume_mode'] = pan['mode']
                event['resume_speed_m_per_s'] = r['command']['speed_m_per_s']
                if hold_start is not None:
                    event['interrupted_hold_s'] = round(now - hold_start, 6)
            episodes.append(event)
            event = None
    if event is not None:
        episodes.append(event)
    return episodes


def pursuit_usage(rows, pivot):
    """Check the wheel target, motion prediction and inward-offset limits on actual driving frames."""
    offsets, lookaheads, cap_sources = [], [], Counter()
    bias_angles, motion_angles = [], []
    capped = predicted = 0
    for r in rows:
        p = r.get('pan', {})
        if p.get('mode') != 'pursuit-preview' or not p['path_supported']:
            continue
        if p.get('pursuit_target_xy') != r['policy']['target']:
            raise ValueError(f"Pan and steering selected different pursuit targets at capture {r['sequence']}")
        magnitude = abs(p['lateral_offset_m'])
        if magnitude > p['offset_cap_m'] + 1e-9:
            raise ValueError(f"Lateral offset exceeds its width cap at capture {r['sequence']}")
        capped += math.isclose(magnitude, p['offset_cap_m'], abs_tol=1e-9)
        predicted += p['prediction_applied']
        offsets.append(magnitude)
        cap_sources[p['cap_source']] += 1
        lookaheads.append(r['policy']['lookahead_m'])
        # Older runs used the wheel target directly and only recorded that point.
        anchor = p.get('preview_target_xy', p['pursuit_target_xy'])
        bearings = [math.atan2(y-pivot[1], x-pivot[0])
                    for x, y in (anchor, p['offset_target_xy'], p['predicted_target_xy'])]
        bias, motion = (abs(math.degrees(math.remainder(b-a, math.tau))) for a, b in pairwise(bearings))
        bias_angles.append(bias)
        motion_angles.append(motion)
    if not offsets:
        return None
    return dict(frames=len(offsets), predicted_frames=predicted, at_cap_frames=capped,
                median_abs_offset_m=median(offsets), max_abs_offset_m=max(offsets),
                median_abs_bias_bearing_change_deg=median(bias_angles),
                median_abs_motion_bearing_change_deg=median(motion_angles),
                lookahead_range_m=[min(lookaheads), max(lookaheads)], cap_sources=cap_sources)


def summarize(batch):
    records = [decode_record(f.read_text()) for f in sorted(batch.glob('*.json'))]
    metrics = compare(records)
    by_case = defaultdict(list)
    next_evidence = {}
    for m in metrics:
        folder = ROOT/m['run']
        rows = [decode_record(line) for line in (folder/'frames.jsonl').read_text().splitlines()]
        setup = decode_record((folder/'setup.json').read_text())
        profile = tomllib.loads(current_profile_bytes(recorded_parameter_file(folder, setup).read_bytes()).decode())
        truth_path = folder/'pan-truth.jsonl'
        m['searches'] = (searches(rows, [decode_record(line) for line in truth_path.read_text().splitlines()],
                                  math.radians(profile['pan']['limit_deg']), profile['pan']['search_hold_s'])
                         if truth_path.exists() else [])
        m['pursuit_usage'] = pursuit_usage(rows, profile['pan']['pivot_xyz_m'])
        next_evidence[m['run']] = evidence_bins(rows, profile['vehicle']['wheelbase_m'])
        by_case[m['case']].append(m)
    for results in by_case.values():
        available = [next_evidence[m['run']] for m in results]
        common = set.intersection(*(set(bins) for bins in available))
        for m, bins in zip(results, available):
            m['common_bilateral_target_bins'] = len(common)
            m['next_view_both_sides_fraction'] = mean(bins[k] for k in common) if common else None
    return metrics


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("batch", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.output.write_text(json.dumps(summarize(args.batch), indent=2, allow_nan=False)+"\n")
