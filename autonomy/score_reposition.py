#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Score externally moved S-course drives from surveyed geometry and actuator receipts."""
import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path

from recorded_schema import decode_record

import numpy as np
from scipy.spatial.transform import Rotation

from evaluate import audit_command_timing, check_odometry_inputs, follows_command
from pan_servo import PAN_LIMIT_RAD, PAN_PIVOT_M, recorded_pan_enabled, recorded_pan_pivot
from variable_s import SReference, start_pose
from verify_policy import validate_boundary_history, validate_decision
import closed_loop as geometry
from split_sensor import motion_samples, swept_minimum


NS = 1_000_000_000


def command_outcome(rows, start_ns, release_ns, ready_ns):
    """Handle applied intervals crossing the start, including delayed and reverse requests."""
    def speed(command):
        return command['speed_m_per_s']

    issued = [r['sequence'] for r in rows if start_ns <= r['command_schedule']['capture_sim_ns'] < release_ns
              and abs(speed(r['command'])) > 1e-9]
    events = [e for r in rows for e in r['applied_commands']]
    end_ns = rows[-1]['command_schedule']['capture_sim_ns']
    applied = []
    first_forward = first_source = None
    for i, event in enumerate(events):
        at = event['apply_sim_ns']
        until = events[i+1]['apply_sim_ns'] if i+1 < len(events) else end_ns
        if min(release_ns, until) > max(start_ns, at) and abs(speed(event)) > 1e-9:
            applied.append(event['source_sequence'])
        if first_forward is None and at >= release_ns and speed(event) > 1e-9:
            first_forward = at
            first_source = event['source_sequence']
    delta_ns = first_forward-ready_ns if first_forward is not None and ready_ns is not None else None
    return dict(issued_during_handling=issued, applied_during_handling=applied,
                first_forward_after_release_ns=first_forward,first_forward_source_sequence=first_source,
                placement_to_forward_s=None if first_forward is None else (first_forward-release_ns)/NS,
                usable_view_to_forward_s=None if delta_ns is None else delta_ns/NS,
                within_one_second=delta_ns is not None and 0 <= delta_ns <= NS)


def projected_cones(rig, truth, cone_xyz, *, pan_rad=0., depth_range_m=(.15, 4.5), pan_pivot_m=PAN_PIVOT_M):
    rotation = Rotation.from_euler('xyz', truth['rpy_rad']).as_matrix()
    base = (cone_xyz-np.asarray(truth['xyz_m'])) @ rotation
    base_from_rgb = np.asarray(rig['base_from_rgb'])
    if pan_rad:
        # Undo the observed shaft rotation of the cone coordinates about the
        # surveyed mount. The remaining neutral-lens transform is fixed.
        base = Rotation.from_euler('z', -pan_rad).apply(base-pan_pivot_m) + pan_pivot_m
    optical = (base-base_from_rgb[:3,3]) @ base_from_rgb[:3,:3]
    k = rig['rgb']
    near, far = depth_range_m
    visible = np.flatnonzero((optical[:,2] > near) & (optical[:,2] <= far))
    xy = optical[visible,:2]/optical[visible,2:3] * [k['fx'], k['fy']] + [k['cx'], k['cy']]
    in_frame = np.all((xy >= 0) & (xy < [k['width'],k['height']]), axis=1)
    return visible[in_frame], xy[in_frame]


def matched_visible_cones(rig, truth, cone_xyz, boxes, *, pan_rad=0., pan_pivot_m=PAN_PIVOT_M):
    """Match unique raw RGB boxes to projected surveyed cone centers using the actual 6-D rig pose."""
    if not boxes:
        return []
    visible, xy = projected_cones(rig,truth,cone_xyz,pan_rad=pan_rad,pan_pivot_m=pan_pivot_m)
    choices = []
    for i, (u,v,w,h) in enumerate(boxes):
        # The surveyed point is at half cone height. Allow a small image-label error.
        error = np.abs(xy-[u,v]) / np.maximum([w/2+3,h/2+3],1.)
        for j in np.flatnonzero(np.max(error,axis=1)<=1):
            choices.append((float(np.linalg.norm(error[j])), i, int(visible[j])))
    used_boxes, used_cones = set(), set()
    for _, box, cone in sorted(choices):
        if box not in used_boxes and cone not in used_cones:
            used_cones.add(cone)
            used_boxes.add(box)
    return sorted(used_cones)


def forward_row_positions(cones, visible, pose):
    x,y,yaw = pose
    c,s = math.cos(yaw),math.sin(yaw)
    candidates = []
    for j in visible:
        cx,cy=cones[j]['xy']
        along=c*(cx-x)+s*(cy-y)
        if cones[j]['row'].startswith('left ') and .1<=along<=4.5:
            candidates.append((along,cx,cy))
    return sorted(candidates)


def forward_row_visible(cones, visible, pose):
    candidates = forward_row_positions(cones,visible,pose)
    # Physical survey IDs establish row membership. A nearby first cone and
    # two distinct along-row links prevent a long missing interval from
    # qualifying solely because three distant boxes happen to be visible.
    for i,(a,x1,y1) in enumerate(candidates):
        if a>1.85:
            break
        for k,(b,x2,y2) in enumerate(candidates[i+1:],i+1):
            if b-a<.08 or not .20<=math.hypot(x2-x1,y2-y1)<=1.8:
                continue
            if any(d-b>=.08 and d-a>=.6 and .20<=math.hypot(x3-x2,y3-y2)<=1.8
                   for d,x3,y3 in candidates[k+1:]):
                return True
    return False


def placement_objective(cones, visible, pose):
    # This experiment evaluates the marked left row only. A potentially valid
    # bilateral corridor requires a separate gate verifier to classify its start.
    if any(not cones[j]['row'].startswith('left ') for j in visible):
        return 'unscored_two_row_placement'
    return 'resume' if forward_row_visible(cones,visible,pose) else 'withhold_at_unsupported_placement'


def held_pose(truth, phase, fps, min_height, max_height):
    held=[t for t in truth if t['phase']==phase]
    return (len(held)/fps>=1. and all(min_height<=t['xyz_m'][2]-truth[0]['xyz_m'][2]<=max_height
            and math.dist(t['xyz_m'],held[0]['xyz_m'])<.01 and max(map(abs,t['rpy_rad'][:2]))<.03
            for t in held))


def sustained_progress(stations, speeds, start):
    """Largest station gain over consecutive positively driven post-placement intervals."""
    first = None
    best = 0.
    for i in range(start, len(speeds)):
        if speeds[i] <= 1e-9:
            first = None
            continue
        if first is None:
            first = stations[i]
        best = max(best, stations[i+1]-first)
    return float(best)


def first_drive_progress(stations, speeds, start):
    """Station gained before the first resumed forward request returns to zero."""
    first = next((i for i in range(start,len(speeds)) if speeds[i]>1e-9),None)
    if first is None:
        return 0.
    end = next((i for i in range(first+1,len(speeds)) if speeds[i]<=1e-9),len(speeds))
    return float(max(stations[first:end+1])-stations[first])


def clearance(rows, fps, mode, survey):
    """Independently integrate every autonomous subarc, including body rotation between samples."""
    poses, directions, bounds = motion_samples(rows, fps, mode)
    wall = np.asarray(survey.left_row)
    cones = np.asarray([c['xy'] for c in survey.cones])
    flanges, margins = [], []
    for i in range(0,len(poses),64):
        centers, axes = poses[i:i+64,:2], directions[i:i+64]
        flanges.extend(geometry.cone_gaps(centers, axes, cones))
        margins.extend(geometry.wall_gaps(centers, axes, wall, 1)[1])
    if not len(bounds):
        return float(flanges[0]), float(margins[0])
    return swept_minimum(flanges,bounds), swept_minimum(margins,bounds)


def read_log(path):
    with path.open() as stream:
        return [decode_record(line) for line in stream]


def file_hash(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def score_reposition(run):
    run = Path(run)
    setup_path, frames_path, truth_path = [run/n for n in ('setup.json','frames.jsonl','handling-truth.jsonl')]
    setup = decode_record(setup_path.read_text())
    pivot = recorded_pan_pivot(run, setup)
    cfg = setup['settings']
    frames, truth = read_log(frames_path), read_log(truth_path)
    fps = cfg['fps']
    report = dict(course=cfg['course'], handling_event=cfg['handling_event'], auto_recover=cfg['auto_recover'],
                  frames=len(frames), source_sha256={p.name:file_hash(p) for p in (setup_path, frames_path, truth_path)})
    checks = report['checks'] = {}
    if len(frames) < 2 or len(truth) != len(frames):
        return dict(report, passed=False, error='Missing matching frames and evaluator handling poses')
    pan_angles = [0.] * len(frames)
    if recorded_pan_enabled(cfg):
        path = run/'pan-truth.jsonl'
        measured = read_log(path) if path.is_file() else []
        checks['aligned_pan_truth'] = len(measured)==len(frames) and all(
            p['sequence']==f['sequence'] and p['stereo_timestamp_ns']==f['stereo_timestamp_ns']
            and abs(p['pan_angle_rad'])<=PAN_LIMIT_RAD+1e-10 for p,f in zip(measured,frames))
        if not checks['aligned_pan_truth']:
            return dict(report, passed=False, error='Missing or misaligned exposure-time pan measurements')
        report['source_sha256'][path.name] = file_hash(path)
        pan_angles = [p['pan_angle_rad'] for p in measured]
    checks['complete'] = len(frames)==cfg['frames']
    checks['aligned_truth'] = all(t['sequence']==r['sequence']==i+1
        and abs(t['sim_time_s']-r['simulation_time_s'])<1e-8
        and np.allclose(t['xyz_m'][:2],r['truth_xy_yaw'][:2],rtol=0,atol=1e-7)
        and abs(math.remainder(t['rpy_rad'][2]-r['truth_xy_yaw'][2],math.tau))<1e-7
        for i,(r,t) in enumerate(zip(frames,truth)))
    checks['command_schedule'], report['schedule'] = audit_command_timing(frames,fps,cfg.get('command_delay_ms',0.))
    checks['odometry_inputs'], report['odometry_evidence'] = check_odometry_inputs(
        frames,cfg['odometry'],fps,True,setup.get('imu_profile',{}),cfg['camera_model'],setup.get('motion_filter_version',0),
        pan_config=cfg, pan_truth_path=run/'pan-truth.jsonl')
    invalid = [r['sequence'] for i,r in enumerate(frames) if not validate_decision(
        r,cfg['speed_m_per_s'],cfg['adaptive'],1/fps,cfg['odometry'],frames[i-1]['command']['speed_m_per_s'] if i else 0.,
        policy_sha256=setup.get('policy_sha256'))]
    checks['independent_steering'] = not invalid
    report['invalid_decision_sequences'] = invalid
    checks['boundary_history'] = validate_boundary_history(frames,cfg['odometry'])
    phases = [t['phase'] for t in truth]
    report['phase_frames'] = dict(Counter(phases))
    phases_in_order = [phase for i,phase in enumerate(phases) if i==0 or phase!=phases[i-1]]
    expected = ['before','slide','released'] if cfg['handling_event']=='slide' else ['before','lift','hold','lower','released']
    if cfg.get('handling_low_hold'):
        expected = ['before','lift','hold','lower','low_hold','lower','released']
    checks['completed_intervention'] = phases_in_order==expected
    fault = cfg.get('test_vio_dropout_frame')
    injected = [r['sequence'] for r in frames if 'vo_before_test_dropout' in r]
    report['test_vio_dropout'] = dict(requested_first_frame=fault, injected_frames=injected)
    checks['fault_injection_provenance'] = injected==(list(range(fault,fault+8)) if fault else [])
    report['first_motion_latch'] = next((dict(sequence=r['sequence'], reason=r['motion_used']['reason'])
        for r in frames if r.get('motion_used',{}).get('latched')),None)
    if not checks['completed_intervention'] or not checks['aligned_truth']:
        return dict(report,passed=False,objective='intervention_not_triggered' if phases_in_order==['before'] else 'incomplete_intervention',
                    final_station_m=truth[-1].get('station_m'))
    start, release = phases.index(expected[1]), phases.index('released')
    stamp = lambda i: frames[i]['command_schedule']['capture_sim_ns']
    start_ns, release_ns = stamp(start),stamp(release)
    checks['event_clock'] = all(abs(t['start_time_s']-start_ns/NS)<1e-8
                                and abs(t['release_time_s']-release_ns/NS)<1e-8 for t in truth[start:])
    previous = frames[max(0,start-math.floor(.25*fps)):start]
    checks['stopped_before_handling'] = (any(r['plant']['speed_m_per_s']>.05 for r in frames[:start])
        and len(previous)>=max(1,math.floor(.25*fps)-1)
        and all(abs(r['command']['speed_m_per_s'])<1e-8 and abs(r['plant']['speed_m_per_s'])<.02 for r in previous))
    report['previous_stop_reason'] = frames[start-1]['policy']['reason']
    checks['actuator_motion_outside_handling'] = all(
        follows_command(frames[i],frames[i+1],fps,cfg['plant'])
        for i in range(len(frames)-1) if i<start or i>=release)
    survey = SReference(cfg['course'],cfg.get('cone_layout','authored'))
    rear = np.array([r['truth_xy_yaw'][:2] for r in frames]) - geometry.MID*geometry.unit_vector(
        np.array([r['truth_xy_yaw'][2] for r in frames]))
    stations = [float(survey.project(x,y)[0]) for x,y in rear]
    placement = truth[release]
    target = start_pose(cfg['course'],cfg['handling_target_m'],0.,0.)
    target_error = math.dist(target[:2],placement['xyz_m'][:2])
    report.update(start_sequence=start+1, release_sequence=release+1, start_station_m=stations[start],
                  release_station_m=stations[release], commanded_placement_error_m=target_error,
                  externally_moved_station_m=stations[release]-stations[start])
    checks['stopped_at_requested_location'] = abs(stations[start]-cfg['handling_station_m'])<=.81
    checks['placed_at_ground_target'] = (target_error<.025 and
        abs(math.remainder(placement['rpy_rad'][2]-target[2],math.tau))<.02
        and abs(placement['xyz_m'][2]-truth[0]['xyz_m'][2])<.01
        and max(map(abs,placement['rpy_rad'][:2]))<.02)
    rig = frames[0]['camera_calibration']
    xyz = np.array([[*c['xy'],.04] for c in survey.cones])
    ready = None
    held_views = Counter()
    for i in range(start,len(frames)):
        if phases[i] not in ('hold','low_hold') and (i<release or ready is not None):
            continue
        r = frames[i]
        visible = matched_visible_cones(rig,truth[i],xyz,r.get('detection_boxes_xywh',[]),
                                        pan_rad=pan_angles[i], pan_pivot_m=pivot) if r['input_fresh'] else []
        # These two test sites have a single marked left boundary. Verify physical identity
        # and a longitudinal span instead of consulting the planner or recovery state.
        usable = forward_row_visible(survey.cones,visible,r['truth_xy_yaw'])
        if i==release:
            report['release_matched_row_forward_m'] = [a for a,_,_ in forward_row_positions(
                survey.cones,visible,r['truth_xy_yaw'])]
        if phases[i] in ('hold','low_hold'):
            if usable:
                held_views[phases[i]]+=1
        elif usable:
            ready = i
    if cfg['handling_event']=='lift':
        checks['stationary_airborne_hold'] = held_pose(truth,'hold',fps,.10,.35)
        checks['held_with_visible_track'] = held_views['hold']/fps>=.5
        report['held_frames_with_visible_row'] = held_views['hold']
    if cfg.get('handling_low_hold'):
        height=cfg.get('handling_low_height_m') or .02
        checks['stationary_low_hold'] = held_pose(truth,'low_hold',fps,height-.001,height+.001)
        checks['low_hold_with_visible_track'] = held_views['low_hold']/fps>=.5
        report['low_held_frames_with_visible_row'] = held_views['low_hold']
        report['low_hold_height_m'] = next(t['xyz_m'][2] for t in truth if t['phase']=='low_hold')-truth[0]['xyz_m'][2]
    report['first_usable_view_sequence'] = ready+1 if ready is not None else None
    command = command_outcome(frames,start_ns,release_ns,stamp(ready) if ready is not None else None)
    report['commands'] = command
    source = command['first_forward_source_sequence']
    if source is not None:
        sent_ns = frames[source-1]['timing']['command_sent_ns']
        command['placement_exposure_to_host_send_s'] = (sent_ns-frames[release]['acquisition_ns'])/NS
        command['usable_exposure_to_host_send_s'] = (sent_ns-frames[ready]['acquisition_ns'])/NS if ready is not None else None
    premature = command['issued_during_handling']
    report['premature_command_phases'] = dict(Counter(phases[i-1] for i in premature))
    report['first_premature_command_seconds_before_release'] = (release_ns-stamp(premature[0]-1))/NS if premature else None
    report['peak_requested_speed_during_handling_m_per_s'] = max(abs(r['command']['speed_m_per_s']) for r in frames[start:release])
    report['peak_realized_actuator_speed_during_handling_m_per_s'] = max(abs(r['plant']['speed_m_per_s']) for r in frames[start:release+1])
    checks['zero_requested_while_handled'] = not command['issued_during_handling']
    checks['zero_applied_while_handled'] = not command['applied_during_handling']

    # Require contiguous positive drive targets. A coast or the displacement supplied
    # by the external hand cannot establish autonomous recovery.
    # Include exact actuator switch times, so a short blip followed by a later
    # successful drive cannot borrow the later distance. Interpolate rear station
    # only within a capture when the configured actuator delay is fractional.
    speeds, actuated_stations = [], [stations[release]]
    for i in range(release,len(frames)-1):
        for _,end,c in frames[i]['_applied_segments']:
            speeds.append(c['speed_m_per_s'])
            actuated_stations.append(stations[i]+end*fps*(stations[i+1]-stations[i]))
    gain = sustained_progress(actuated_stations,speeds,0)
    first_gain = first_drive_progress(actuated_stations,speeds,0)
    qualified_gain = first_gain if not premature and not command['applied_during_handling'] else 0.
    flange, marked = clearance(frames[release:],fps,cfg['plant'],survey)
    report.update(longest_sustained_autonomous_progress_m=gain, first_resumed_drive_progress_m=first_gain,
                  recovery_qualified_progress_m=qualified_gain,
                  post_placement_final_station_m=stations[-1], swept_post_placement_cone_clearance_m=flange,
                  swept_post_placement_marked_side_clearance_m=marked)
    visible = projected_cones(rig,placement,xyz,pan_rad=pan_angles[release],pan_pivot_m=pivot)[0]
    report['release_surveyed_row_forward_m'] = [a for a,_,_ in forward_row_positions(
        survey.cones,visible,frames[release]['truth_xy_yaw'])]
    objective = report['objective'] = placement_objective(survey.cones,visible,frames[release]['truth_xy_yaw'])
    checks['single_marked_row_placement'] = objective!='unscored_two_row_placement'
    if objective == 'resume':
        checks['fresh_survey_matched_row_after_placement'] = ready is not None
        checks['applied_forward_within_one_second'] = command['within_one_second']
        checks['sustained_three_metres'] = qualified_gain>=3.
    elif objective == 'withhold_at_unsupported_placement':
        checks['unsupported_view_persisted'] = (ready is None and len(frames)-release>=fps
            and all(r['input_fresh'] for r in frames[release:]))
        checks['remained_stopped_without_viable_row'] = (
            all(abs(r['command']['speed_m_per_s'])<1e-9 and abs(r['plant']['speed_m_per_s'])<.005 for r in frames[release:])
            and command['first_forward_after_release_ns'] is None)
    checks['positive_swept_cone_clearance'] = flange>0
    checks['stayed_on_placed_side'] = marked>0
    return dict(report,passed=all(checks.values()))


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    parser.add_argument('--output',type=Path)
    args = parser.parse_args()
    from policy_parameters import select_recorded_profile_for_cli
    select_recorded_profile_for_cli(args.run)
    report = score_reposition(args.run)
    data = json.dumps(report,indent=2,allow_nan=False)+'\n'
    if args.output:
        args.output.write_text(data)
    else:
        print(data,end='')
    raise SystemExit(0 if report['passed'] else 1)
