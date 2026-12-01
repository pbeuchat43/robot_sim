#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Score matched camera-only preview distances from recorded Isaac exposures and surveyed fixtures."""
import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import tomllib

from recorded_schema import current_profile_bytes, decode_record

import numpy as np
from scipy.spatial import cKDTree

from compare_uturn_lookaheads import analyze as analyze_turn, lookahead_matches, matched_conditions
from courses import get_course, legacy_missing_cones
from evaluate import CONES
from policy_parameters import recorded_parameter_file
from run_camera_preview_study import CASES, RADII, arguments
from score_reposition import projected_cones
from split_sensor import fixture_clearances, motion_samples
from stress_series.shuttle import RowClearance
from variable_s import ROOT, SReference, course_archive, course_scene


DEST = ROOT / 'docs/camera-preview-study'


def read(path):
    return decode_record(path.read_text())


def lines(path):
    with path.open() as f:
        return list(map(decode_record, f))


def selected(policy):
    ids = set(policy.get('boundary_cone_ids', ()))
    ids.update(i for gate in policy['gate_cone_ids'] for i in gate)
    return [cone_estimate for cone_estimate in policy['cone_estimates'] if cone_estimate['cone_id'] in ids]


def cone_estimate_statistics(rows, rear_x, near_m, fresh_age):
    """Count unique selected IDs separately on each positive drive command, including empty near windows."""
    ages = {k: [] for k in ('all', 'near', 'single_boundary_near')}
    empty_fresh = Counter()
    count_frames = Counter()
    for row in rows:
        if row['command']['speed_m_per_s'] <= 0.:
            continue
        p = row['policy']
        cone_estimates = selected(p)
        near = [t for t in cone_estimates if t['xy'][0] >= rear_x and math.dist(t['xy'], (rear_x, 0.)) <= near_m]
        groups = [('all', cone_estimates), ('near', near)]
        if p['path_mode'] == 'single_boundary':
            groups.append(('single_boundary_near', near))
        for name, group in groups:
            current = [t['unseen_s'] for t in group]
            ages[name].extend(current)
            count_frames[name] += 1
            empty_fresh[name] += not any(a <= fresh_age for a in current)
    result = {}
    for name, a in ages.items():
        updated = a.count(0.)
        n = count_frames[name]
        result[name] = dict(drive_frames=n, cone_estimate_selections=len(a), updated_this_capture=updated,
                            fresh_within_age_limit=sum(x <= fresh_age for x in a),
                            mean_updated_per_drive_frame=updated/n if n else None,
                            drive_frames_without_fresh=empty_fresh[name],
                            median_age_s=float(np.median(a)) if a else None,
                            p95_age_s=float(np.percentile(a, 95)) if a else None, max_age_s=max(a, default=None))
    return result


def event(row, station):
    return dict(capture=row['sequence'], time_s=row['simulation_time_s'], rear_station_m=float(station))


def bilateral_return(rows, stations, counts, start):
    """Find real cross-row driving and the first uninterrupted 3 m span from the selected reference."""
    result = dict(cross_row_frames=0, first_cross_row=None, first_sustained_start=None,
                  sustained_confirmed=None, longest_continuous_m=0.)
    first = None
    for i in range(start, len(rows)):
        if not counts[i]:
            first = None
            continue
        result['cross_row_frames'] += 1
        if result['first_cross_row'] is None:
            result['first_cross_row'] = dict(**event(rows[i], stations[i]), matched_gates=counts[i])
        if first is None:
            first = i
        distance = float(stations[i]-stations[first])
        result['longest_continuous_m'] = max(result['longest_continuous_m'], distance)
        if result['sustained_confirmed'] is None and distance >= 3.:
            result['first_sustained_start'] = event(rows[first], stations[first])
            result['sustained_confirmed'] = event(rows[i], stations[i])
    return result


class InstalledCones:
    """Only the offline scorer associates cone estimates with physical marker identities."""
    def __init__(self, cones):
        self.xy = np.array([c['xy'] for c in cones])
        self.rows = np.array([c['row'] for c in cones])
        self.tree = cKDTree(self.xy)

    def ids_for(self, base_xy, pose):
        if not len(base_xy):
            return []
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        world = np.asarray(base_xy) @ [[c,s],[-s,c]] + [x,y]
        d, ids = self.tree.query(world, k=2)
        return [int(k[0]) if gap[0] <= .15 and gap[1]-gap[0] >= .05 else None
                for gap, k in zip(d, ids)]

    def rows_for(self, base_xy, pose):
        return [self.rows[i] if i is not None else None for i in self.ids_for(base_xy, pose)]


def cross_row_gates(row, survey, row_a, row_b):
    """Count selected gates between the requested physical rows; both endpoints must match."""
    p = row['policy']
    if p['path_mode'] != 'bilateral_delaunay' or row['command']['speed_m_per_s'] <= 0.:
        return 0, 0
    used = selected(p)
    labels = survey.rows_for([t['xy'] for t in used], row['truth_xy_yaw'])
    by_id = {t['cone_id']: (label,t['unseen_s']) for t,label in zip(used,labels)}
    supported, updated = 0, 0
    for left, right in p['gate_cone_ids']:
        (a,age_a), (b,age_b) = by_id[left], by_id[right]
        if a in row_a and b in row_b or b in row_a and a in row_b:
            supported += 1
            updated += (age_b if b in row_b else age_a) == 0.
    return supported, updated


def transition_metrics(rows, shaft, cfg, profile):
    reference = SReference(cfg['course'], cfg['cone_layout'])
    survey = InstalledCones(reference.cones)
    returning = 'right exit outer'
    returns = survey.xy[survey.rows == returning]
    xyz = np.column_stack((returns, np.full(len(returns), .04)))
    counts, counts_updated, stations = [], [], []
    detected_cones, selected_cones, updated_cones = [], [], []
    first_in_view = first_observed = first_selected = None
    rig = rows[0]['camera_calibration']
    depth = profile['detector']
    depth_range = (depth['min_depth_m'], depth['max_depth_m'])
    for i,(r,angle) in enumerate(zip(rows, shaft, strict=True)):
        x, y, yaw = r['truth_xy_yaw']
        cs, sn = math.cos(yaw), math.sin(yaw)
        station = reference.project(x-.16*cs, y-.16*sn)[0]
        stations.append(station)
        if first_in_view is None:
            visible, _ = projected_cones(rig, dict(xyz_m=[x,y,0.], rpy_rad=[0.,0.,yaw]), xyz, pan_rad=angle,
                                         depth_range_m=depth_range, pan_pivot_m=profile['pan']['pivot_xyz_m'])
            if np.any((returns[visible]-[x,y]) @ [cs,sn] > 0.):
                first_in_view = i
        observed = survey.ids_for(r['observations'],r['truth_xy_yaw']) if r['input_fresh'] else []
        observed_return_cones = {k for k in observed if k is not None and survey.rows[k]==returning}
        if first_observed is None and observed_return_cones:
            first_observed = i
        detected_cones.append(observed_return_cones)
        used = selected(r['policy']) if r['command']['speed_m_per_s']>0. else []
        matches = survey.ids_for([t['xy'] for t in used], r['truth_xy_yaw'])
        returning_cone_estimates = [(t,k) for t,k in zip(used,matches) if k is not None and survey.rows[k]==returning]
        selected_cones.append({k for _,k in returning_cone_estimates})
        updated_cones.append({k for t,k in returning_cone_estimates if t['unseen_s']==0.})
        cross, updated = cross_row_gates(r, survey, {'left continuous outer'}, {returning})
        counts.append(cross)
        counts_updated.append(updated)
        if updated and first_selected is None:
            first_selected = i
    start = first_in_view if first_in_view is not None else len(rows)
    from_view = bilateral_return(rows, stations, counts, start)
    result = dict(first_returning_cone_route_station_m=min(c['route_station_m'] for c in reference.cones if c['row']==returning),
                  first_returning_cone_in_forward_rgb=None, first_observed_returning_cone=None,
                  first_cross_row_gate_with_returning_cone_estimate_updated_now=None, from_first_forward_rgb=from_view,
                  from_rear_station_55m=bilateral_return(rows, stations, counts,
                                           next((i for i,s in enumerate(stations) if s >= 55.), len(rows))),
                  cross_row_driving_frames_with_returning_cone_estimate_updated_now=sum(bool(n) for n in counts_updated[start:]),
                  time_from_first_forward_rgb_to_sustained_start_s=None,
                  time_from_first_forward_rgb_to_sustained_confirmation_s=None)
    for key,idx in [('first_returning_cone_in_forward_rgb',first_in_view), ('first_observed_returning_cone',first_observed),
                    ('first_cross_row_gate_with_returning_cone_estimate_updated_now', first_selected)]:
        if idx is not None:
            result[key] = event(rows[idx], stations[idx])
    if from_view['sustained_confirmed']:
        for field, key in [('start','first_sustained_start'),('confirmation','sustained_confirmed')]:
            result['time_from_first_forward_rgb_to_sustained_'+field+'_s'] = (
                from_view[key]['time_s'] - rows[start]['simulation_time_s'])
    start_capture = from_view['first_cross_row']
    if start_capture:
        i = start_capture['capture'] - 1
        start_capture.update(returning_cones_observed=len(detected_cones[i]), returning_cones_selected=len(selected_cones[i]),
                             selected_returning_cones_updated_now=len(updated_cones[i]))
    for name, history in [('observed',detected_cones),('selected',selected_cones),('selected_and_updated',updated_cones)]:
        after = history[start:]
        result['returning_cones_'+name+'_after_first_forward_rgb'] = dict(
            distinct_surveyed_cones=len(set().union(*after)), total_cone_exposures=sum(map(len,after)),
            exposures_with_at_least_one=sum(map(bool,after)))
    one_sided = [i for i,s in enumerate(stations) if 29. <= s <= 49.]
    result['one_row_section_29_to_49m'] = single_row_evidence(
        [rows[i] for i in one_sided], np.array([shaft[i] for i in one_sided]), 'left', profile)
    return result


def single_row_evidence(rows, shaft, side, profile):
    drive = [r['command']['speed_m_per_s'] > 0. for r in rows]
    signed = np.degrees(shaft)[drive] * (1. if side=='left' else -1.)
    decisions = [r['policy'] for r,active in zip(rows,drive) if active]
    modes = Counter(p['path_mode'] for p in decisions)
    declared = Counter(p.get('boundary_side') for p in decisions if p['path_mode']=='single_boundary')
    return dict(known_row_side=side, drive_frames=len(decisions), positive_commands_by_mode=dict(modes),
                inferred_sides_on_single_row_commands=dict(declared),
                mean_signed_shaft_angle_toward_known_side_deg=float(np.mean(signed)) if len(signed) else None,
                drive_frames_shaft_turned_toward_known_side=int(np.sum(signed>0.)),
                selected_cone_estimates=cone_estimate_statistics(rows,-profile['vehicle']['wheelbase_m']/2,
                    1.+profile['row_evidence']['anchor_extension_m'],profile['row_evidence']['fresh_age_s'])['near'])


def turn_landmarks(end, rows, shaft, metric, layout):
    archive = course_archive('double-turnaround-j08', layout)
    marks = archive['geometry']['landmarks']
    origin = np.array(marks[end+'_center'])
    axis = origin-marks[end+'_mouth']
    axis /= np.linalg.norm(axis)
    arm = metric['visit'].get('entry_arm')
    survey = InstalledCones(archive['placements']['j08']['cones'])
    poses = np.asarray([r['truth_xy_yaw'] for r in rows])
    rear = poses[:,:2] - .16*np.column_stack((np.cos(poses[:,2]),np.sin(poses[:,2])))
    delta = rear-origin
    q = delta @ axis
    lateral = delta @ [-axis[1],axis[0]]
    arc = np.degrees(np.arctan2(q, lateral*(1 if arm=='left' else -1)))
    def snapshot(i):
        r = rows[i]
        cone_estimates = selected(r['policy'])
        return dict(capture=r['sequence'], time_s=r['simulation_time_s'], polar_angle_deg=float(arc[i]),
                    physical_pan_deg=math.degrees(shaft[i]), path_mode=r['policy']['path_mode'],
                    fresh_observations=r['policy']['accepted_observation_count'], selected=len(cone_estimates),
                    updated_selected=sum(t['unseen_s']==0. for t in cone_estimates),
                    oldest_selected_s=max((t['unseen_s'] for t in cone_estimates),default=None))
    def first(predicate):
        return next((i for i in range(len(rows)) if predicate(i)), None)
    entered = first(lambda i: q[i]>=0.) if arm else None
    nose = first(lambda i: q[i]>=0. and arc[i]>=90.) if entered is not None else None
    stop = first(lambda i: i>=entered and rows[i]['command']['speed_m_per_s']==0.) if entered is not None else None
    result = dict(turn_in=snapshot(entered) if entered is not None else None,
                  first_zero_in_or_after_arc=snapshot(stop) if stop is not None else None,
                  first_nose_crossing=snapshot(nose) if nose is not None else None, post_nose_cross_row=None)
    if entered is not None:
        arc_rows = [r for i,r in enumerate(rows) if i>=entered and q[i]>=0.]
        result['arc_selected_near_cone_estimates'] = cone_estimate_statistics(arc_rows,-.16,1.75,.36)['near']
        if stop is not None and stop>entered:
            result['last_supported_before_first_arc_stop'] = snapshot(stop-1)
    if nose is not None:
        outer = {'left outer','right outer'}
        divider = {end+' inner bulb divider',end+' approach divider'}
        counts = [cross_row_gates(r,survey,outer,divider)[0] if i>=nose else 0 for i,r in enumerate(rows)]
        travel = np.r_[0., np.cumsum(np.linalg.norm(np.diff(rear,axis=0),axis=1))]
        resumed = bilateral_return(rows, travel, counts, nose)
        # A hairpin folds back; accumulated rear-axle distance replaces route station in these events.
        for v in resumed.values():
            if isinstance(v, dict):
                v['rear_distance_from_spawn_m'] = v.pop('rear_station_m')
        result['post_nose_cross_row'] = resumed
    return result


def camera_metrics(rows, shaft, requested, wheel_radius):
    sources, modes = Counter(), Counter()
    actual = []
    target_error = []
    short = 0
    for row in rows:
        pan = row['pan']
        modes[pan['mode']] += 1
        source = pan.get('preview_target_source')
        if source is None:
            if pan['path_supported'] and pan.get('pursuit_target_xy') is not None:
                raise ValueError('Missing camera preview diagnostics for a supported target')
            continue
        if not math.isclose(pan['preview_requested_radius_m'], requested, abs_tol=1e-9):
            raise ValueError('Preview radius conflicts with profile')
        target = pan['preview_target_xy']
        measured = math.dist(target, (-.16,0.))
        if not math.isclose(measured, pan['preview_actual_radius_m'],abs_tol=1e-7):
            raise ValueError('Camera target range disagrees with logged anchor')
        sources[source] += 1
        actual.append(measured)
        short += measured < requested-1e-6
        target_error.append(math.dist(target, row['policy']['target']))
    if requested==wheel_radius and max(target_error, default=0.)>1e-6:
        raise ValueError('Equal-radius camera and wheel targets disagree')
    is_driving = [r['command']['speed_m_per_s'] > 0. for r in rows]
    pan_deg = np.degrees(shaft)
    driving = pan_deg[is_driving]
    return dict(target_source_frames=dict(sources), pan_mode_frames=dict(modes), supported_target_frames=len(actual),
                no_preview_target_frames=len(rows)-len(actual), actual_shorter_than_requested_frames=short,
                actual_target_radius_range_m=[min(actual),max(actual)] if actual else None,
                max_camera_vs_wheel_target_distance_m=max(target_error,default=None),
                exposure_pan_range_deg=[float(min(pan_deg)),float(max(pan_deg))],
                drive_exposure_pan_range_deg=[float(min(driving)),float(max(driving))] if len(driving) else None,
                mean_abs_drive_exposure_pan_deg=float(np.mean(abs(driving))) if len(driving) else None,
                p95_abs_drive_exposure_pan_deg=float(np.percentile(abs(driving),95)) if len(driving) else None,
                shaft_travel_deg=float(np.sum(abs(np.diff(pan_deg)))))


def archived_turn_control(end, rows, shaft, old_batch, setup, profile):
    manifest = read(old_batch / f'marked-{end}-1.0.json')
    run = ROOT / manifest['run']
    old = lines(run/'frames.jsonl')
    old_shaft = lines(run/'pan-truth.jsonl')
    if len(old)!=len(rows) or len(old_shaft)!=len(rows):
        raise ValueError('Historical control has different duration')
    pans = np.degrees(shaft-np.array([r['pan_angle_rad'] for r in old_shaft]))
    delta = np.array([r['truth_xy_yaw'] for r in rows])-np.array([r['truth_xy_yaw'] for r in old])
    old_setup = read(run/'setup.json')
    old_profile = tomllib.loads(current_profile_bytes(recorded_parameter_file(run,old_setup).read_bytes()).decode())
    without_radius = {**profile,'pan':{k:v for k,v in profile['pan'].items() if k!='pursuit_preview_radius_m'}}
    def conditions(archive):
        settings = {k:v for k,v in archive['settings'].items() if k!='timeout'}
        scene = str(course_scene(settings['course'],settings['cone_layout']).relative_to(ROOT))
        return (settings,archive['spawn_base_xy_yaw'],archive['engine'],archive['isaac_version'],
                archive['effective_imu_profile_sha256'],archive['source_sha256'][scene])
    if conditions(old_setup)!=conditions(setup) or old_profile!=without_radius:
        raise ValueError(f'Archived coupled control differs in conditions at {end}')
    return dict(run=manifest['run'], frames=len(rows), archived_spawn=old_setup['spawn_base_xy_yaw'],
                max_abs_exposure_pan_difference_deg=float(np.max(abs(pans))),
                rms_exposure_pan_difference_deg=float(np.sqrt(np.mean(pans**2))),
                max_translation_difference_m=float(np.max(np.linalg.norm(delta[:,:2],axis=1))),
                equal_command_frames=sum(r['command']==o['command'] for r,o in zip(rows,old)),
                equal_path_mode_frames=sum(r['policy']['path_mode']==o['policy']['path_mode'] for r,o in zip(rows,old)))


def route_score(case, record, rows, cfg, v):
    checks = v['checks']
    details = {}
    scope = len(rows)
    if case in ('east','west'):
        old_style = dict(layout='marked', end=case, lookahead_m=1., run=record['run'])
        metric, _, _, _, _ = analyze_turn(old_style)
        scope = metric['target_section_frames']
        details = {k:metric[k] for k in ('visit','outcome','whole_body_exited','angle_around_bulb_deg',
                                         'furthest_stage','time_to_exit_or_end_s','final_zero_command_s')}
        goal = metric['whole_body_exited'] and bool(metric['visit'].get('legal_return'))
        progress = metric['traveled_to_exit_or_end_m']
        row, flange = metric['row_clearance_m'], metric['flange_clearance_m']
    elif case=='bend':
        omitted = set(legacy_missing_cones('bend')) if cfg['cone_layout']=='missing' else set()
        cones = [c for c in CONES if c.id not in omitted]
        physical_rows = [[(c.x,c.y) for c in cones if c.side==side] for side in ('left','right')]
        xyz, dirs, bounds = motion_samples(rows, cfg['fps'], cfg['plant'])
        gaps = fixture_clearances(xyz, dirs, bounds, RowClearance(physical_rows), np.array([(c.x,c.y) for c in cones]))
        row, flange = gaps['minimum_swept_row_margin_m'], gaps['minimum_swept_body_to_cone_flange_m']
        progress = v['course_progress_m']
        goal = checks['progress']
        details = dict(target_forward_progress_m=5., rms_center_offset_m=v['rms_center_offset_m'],
                       sampled_nominal_lane_clear=checks['inside_boundary'])
    elif case=='fork':
        row = v['minimum_swept_outer_row_margin_m']
        divider = v['minimum_swept_divider_margin_m']
        if divider is not None:
            row = min(row,divider)
        flange = v['minimum_swept_body_to_cone_flange_m']
        goal = checks['reached_finish_gate'] and checks['one_branch']
        progress = v['max_station_m']-v['start_station_m']
        details = {k:v[k] for k in ('max_station_m','branch_driver_relative','occupancy','supported_outer_merge',
                                    'gate_or_path_violations','minimum_swept_divider_margin_m','minimum_swept_outer_row_margin_m')}
        details.update(target_station_m=48.7, verified_branch_plan=checks['near_plan_matches_driven_branch'])
    elif case=='transition':
        row, flange = v['minimum_swept_row_margin_m'], v['minimum_swept_body_to_cone_flange_m']
        goal = checks['reached_finish_gate']
        progress = v['furthest_station_m']-v['start_station_m']
        details = dict(target_station_m=85.25, furthest_station_m=v['furthest_station_m'],
                       native_cross_row_run_after_station_55m=v['longest_continuous_cross_row_drive_after_55m'])
    else:
        scope = v['course_completion']['scored_through_sequence']
        row, flange = v['min_body_to_boundary_margin_m'], v['min_body_to_cone_clearance_m']
        goal = bool(v['course_completion']['open_finish_crossing'])
        progress = v['course_progress_m']
        details = dict(target_station_m=v['course_completion']['required_station_m'],
                       finish_crossing=v['course_completion']['open_finish_crossing'],
                       all_curve_response_checks_passed=checks['opposing_turns'],
                       curve_responses=v['course_completion']['turns'],
                       first_departure=v['first_departure'], rms_center_offset_m=v['rms_center_offset_m'],
                       false_bilateral_drive_frames=v['driving_commands_by_mode'].get('bilateral_delaunay',0),
                       full_recording_false_bilateral_drive_frames=sum(r['command']['speed_m_per_s']>0. and
                           r['policy']['path_mode']=='bilateral_delaunay' for r in rows))
    return dict(goal_reached=goal, positive_swept_clearance=min(row,flange)>0.,
                clear_completion=bool(goal and min(row,flange)>0.), progress_m=progress,
                minimum_swept_row_margin_m=row, minimum_swept_cone_flange_margin_m=flange,
                course_detail=details), scope


def analyze(record, historical):
    case, radius = record['case'], record['camera_radius_m']
    if record['course']!=CASES[case][0] or record['arguments']!=arguments(case):
        raise ValueError(f'{case} manifest conflicts with the study protocol')
    folder = ROOT/record['run']
    setup = read(folder/'setup.json')
    cfg = setup['settings']
    v = read(folder/'verification.json')
    checks = v['checks']
    required = ['complete','command_timing','odometry_inputs','boundary_history']
    required += [next(k for k in ('actuator_replay','motion_from_commands') if k in checks),
                 next(k for k in ('independent_steering','steering_from_cones') if k in checks)]
    if not all(checks[k] for k in required):
        raise ValueError(f'{folder} failed input, actuation, or planner verification')
    profile = tomllib.loads(current_profile_bytes(recorded_parameter_file(folder,setup).read_bytes()).decode())
    fixed = dict(pan_rule='pursuit-preview', camera_model='d455', odometry='vio', vio_motion='screened',
                 plant='limited', adaptive=False, command_delay_ms=0., speed_m_per_s=1., fps=30)
    if (any(cfg[k]!=value for k,value in fixed.items()) or cfg['course']!=record['course']
            or profile['pursuit']['lookahead_m']!=1. or profile['pan']['pursuit_preview_radius_m']!=radius):
        raise ValueError(f'{folder}: mismatch in the recorded study settings')
    scene = course_scene(cfg['course'], cfg['cone_layout'])
    scene_hash = hashlib.sha256(scene.read_bytes()).hexdigest()
    if setup['source_sha256'][str(scene.relative_to(ROOT))]!=scene_hash:
        raise ValueError(f'{folder}: physical scene differs from the archived study scene')
    rows = lines(folder/'frames.jsonl')
    truth = lines(folder/'pan-truth.jsonl')
    if len(rows)!=cfg['frames'] or len(truth)!=len(rows) or any(
            r['sequence']!=t['sequence'] or r['stereo_timestamp_ns']!=t['stereo_timestamp_ns']
            or not lookahead_matches(r['policy'],profile['pursuit'],False) for r,t in zip(rows,truth)):
        raise ValueError(f'{folder}: incomplete or misaligned exposure, wheel-target, or pan history')
    shaft = np.array([t['pan_angle_rad'] for t in truth])
    metric, n = route_score(case,record,rows,cfg,v)
    scope = rows[:n]
    if case.startswith('single-row'):
        side, = {c.side for c in get_course(case).cones}
        metric['one_row_evidence'] = single_row_evidence(scope,shaft[:n],side,profile)
    if case=='transition':
        metric['returning_row'] = transition_metrics(scope,shaft[:n],cfg,profile)
    if case in ('east','west'):
        metric['arc_landmarks'] = turn_landmarks(case,scope,shaft[:n],metric['course_detail'],cfg['cone_layout'])
        if radius==1.:
            metric['historical_coupled_1m'] = archived_turn_control(case,rows,shaft,historical,setup,profile)
    metric.update(case=case,course=cfg['course'],camera_radius_m=radius,run=record['run'],frames=len(rows),
                  scored_exposures=n, matched_detector_frames=sum(r['detector_matched'] for r in rows),
                  fresh_detector_frames=sum(r['input_fresh'] for r in rows),
                  drive_frames=sum(r['command']['speed_m_per_s']>0. for r in scope),
                  positive_commands_by_mode=dict(Counter(r['policy']['path_mode'] for r in scope if r['command']['speed_m_per_s']>0.)),
                  selected_cone_estimates=cone_estimate_statistics(scope,-profile['vehicle']['wheelbase_m']/2,
                      1.+profile['row_evidence']['anchor_extension_m'], profile['row_evidence']['fresh_age_s']),
                  camera=camera_metrics(scope,shaft[:n],radius,1.), native_verifier_passed=v['passed'], native_verifier_failed_checks=[k for k in checks if not checks[k]],
                  profile_sha256=setup['policy_parameters_sha256'], scene_sha256=scene_hash)
    study_pass = metric['clear_completion']
    if case not in ('east','west'):
        study_pass = study_pass and v['passed']
    if case.startswith('single-row'):
        evidence = metric['one_row_evidence']
        study_pass = study_pass and evidence['positive_commands_by_mode']=={'single_boundary':metric['drive_frames']} and (
            evidence['inferred_sides_on_single_row_commands']=={evidence['known_row_side']:metric['drive_frames']})
    if case=='transition':
        study_pass = study_pass and metric['returning_row']['from_rear_station_55m']['sustained_confirmed'] is not None
    metric['study_pass'] = study_pass
    normalized = {**profile,'pan': {k:v for k,v in profile['pan'].items() if k!='pursuit_preview_radius_m'}}
    # The old matched-condition helper excludes duration and the approach pose; check those within each case too.
    conditions = (matched_conditions(setup, normalized), cfg['frames'],cfg['start_station_m'],cfg['cone_layout'],
                  setup['spawn_base_xy_yaw'], scene_hash)
    return metric, conditions


def plot(runs, dest):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle

    cases = [case for case in CASES if any(r['case']==case for r in runs)]
    labels = {'east':'East U-turn','west':'West U-turn','bend':'Ordinary bend','fork':'Mirrored fork',
              'transition':'Returning second row','single-row-left':'Only left row',
              'single-row-right':'Only right row','single-row-irregular':'Irregular right row'}
    fig, ax = plt.subplots(figsize=(10, 2.0+.72*len(cases)))
    fig.subplots_adjust(left=.235,right=.985,bottom=.09,top=.81)
    ink = '#1e3644'
    fig.text(.035,.965,'Camera preview with wheel lookahead fixed at 1.0 m',fontsize=17,weight='bold',color=ink,va='top')
    fig.text(.035,.906,'Each cell gives goal attainment and the closer of the swept row and cone-flange margins.',fontsize=10.1,color=ink)
    for r in runs:
        x,y = RADII.index(r['camera_radius_m']),cases.index(r['case'])
        margin = min(r['minimum_swept_row_margin_m'],r['minimum_swept_cone_flange_margin_m'])
        label = 'Goal reached' if r['goal_reached'] else 'Goal missed'
        if r['case'].startswith('single-row') and r['goal_reached'] and not r['course_detail']['all_curve_response_checks_passed']:
            label += ' †'
        color = '#cde5da' if r['clear_completion'] else '#f5d3cc' if margin<=0. else '#e9e8e2'
        ax.add_patch(Rectangle((x-.49,y-.47),.98,.94,facecolor=color,edgecolor='none'))
        ax.text(x,y-.13,label,va='center',ha='center',weight='bold',color=ink,fontsize=10.3)
        if r['case'] in ('east','west'):
            sub = f"{r['course_detail']['angle_around_bulb_deg']:.0f}° around turn · {margin*100:.1f} cm"
        else:
            sub = f"{r['progress_m']:.1f} m progress · {margin*100:.1f} cm"
        ax.text(x,y+.22,sub,va='center',ha='center',color=ink,fontsize=9.2)
    ax.set(xlim=(-.5,2.5), ylim=(len(cases)-.5,-.5))
    ax.set_xticks(range(3),[f'{r:.1f} m camera' for r in RADII])
    ax.set_yticks(range(len(cases)),[labels[c] for c in cases])
    ax.xaxis.tick_top()
    ax.tick_params(length=0,pad=8,labelcolor=ink)
    for spine in ax.spines.values():
        spine.set_visible(False)
    fig.text(.035,.050,'Green = goal with positive clearance     Grey = goal missed with positive clearance     Red = clearance lost',fontsize=9,color=ink)
    if any(r['case'].startswith('single-row') and r['goal_reached'] and not r['course_detail']['all_curve_response_checks_passed'] for r in runs):
        fig.text(.035,.023,'† The vehicle reached the finish gate but missed the steering or heading criterion on at least one surveyed curve.',fontsize=9,color=ink)
    fig.savefig(dest/'outcomes.png',dpi=160,facecolor='white')
    plt.close(fig)


def plot_single_rows(runs, dest):
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D

    cases = [case for case in CASES if case.startswith('single-row') and any(r['case']==case for r in runs)]
    if not cases:
        return
    colors = {0.5:'#16837f', 1.0:'#ce7135', 1.5:'#625998'}
    fig, axes = plt.subplots(len(cases), 1, figsize=(9.1,1.85+2.30*len(cases)), squeeze=False)
    fig.subplots_adjust(left=.10,right=.985,top=.865,bottom=.14,hspace=.40)
    fig.text(.035,.966,'Driving with one installed row of cones',fontsize=18,weight='bold',color='#203946',va='top')
    fig.text(.035,.914,'Each trace follows the chassis midpoint from rest to the finish gate or the end of the recording.',
             fontsize=10.3,color='#4a6370')
    for ax,case in zip(axes[:,0],cases):
        course = get_course(case)
        xy = np.array([[c.x,c.y] for c in course.cones])
        ax.plot(*xy.T,c='#a4acb5',lw=.9,zorder=1)
        ax.scatter(*xy.T,s=22,marker='^',c='#324758',zorder=3)
        x,y,yaw = course.pose(course.completion_station_m)
        span = .6*np.array([-math.sin(yaw),math.cos(yaw)])
        ax.plot(*np.array([[x,y]-span,[x,y]+span]).T,c='#486675',lw=1.8,ls='--',zorder=1)
        for j,r in enumerate(row for row in runs if row['case']==case):
            with (ROOT/r['run']/'frames.jsonl').open() as stream:
                trace = np.array([decode_record(line)['truth_xy_yaw'][:2] for line in stream][:r['scored_exposures']])
            ax.plot(*trace.T,color=colors[r['camera_radius_m']],lw=[3.2,1.95,1.2][j],ls=['-','--',':'][j],zorder=4)
            if not r['goal_reached']:
                ax.scatter(*trace[-1],s=48,marker='x',lw=1.8,c=colors[r['camera_radius_m']],zorder=6)
        title = {'single-row-left':'Left row','single-row-right':'Right row','single-row-irregular':'Irregular right row'}[case]
        ax.set_title(title,loc='left',fontsize=11.5,color='#203946',weight='bold',pad=2)
        mid = (float(min(xy[:,1]))+float(max(xy[:,1])))/2
        mid += -.25 if case=='single-row-left' else .25
        ax.set(aspect='equal',xlim=(-.65,13.95),ylim=(mid-1.93,mid+1.93),ylabel='y (m)')
        ax.spines[['right','top']].set_visible(False)
        ax.tick_params(labelsize=8.5)
        ax.grid(lw=.55,color='#e1e7eb')
    axes[-1,0].set_xlabel('x (m)')
    handles = [Line2D([],[],color=colors[r],lw=2,ls=style,label=f'{r:.1f} m preview')
               for r,style in zip(RADII,['-','--',':'])]
    handles += [Line2D([],[],marker='^',ls='',color='#324758',label='Installed cone'),
                Line2D([],[],color='#486675',ls='--',lw=1.8,label='Finish gate')]
    if any(not r['goal_reached'] for r in runs if r['case'] in cases):
        handles.append(Line2D([],[],marker='x',ls='',color='#334953',label='Unfinished endpoint'))
    fig.legend(handles=handles,ncols=3,loc='lower center',bbox_to_anchor=(.5,.02),frameon=False,fontsize=9.2)
    fig.savefig(dest/'single-row-paths.png',dpi=160,facecolor='white')
    plt.close(fig)


def compare(folder, dest, cases, historical):
    runs = []
    for case in cases:
        baseline = None
        for radius in RADII:
            record = read(folder/f'{case}-{radius:.1f}.json')
            if (record['case'],record['camera_radius_m'])!=(case,radius):
                raise ValueError(f'Wrong case/radius in manifest: {record}')
            metric, conditions = analyze(record,historical)
            if baseline is not None and conditions!=baseline:
                raise ValueError(f'{case} runs differ in controls, engine, scene, pose, or duration')
            baseline = conditions
            runs.append(metric)
            print(f"{case} {radius:g} m: goal {metric['goal_reached']}, clear {metric['positive_swept_clearance']}, "
                  f"progress {metric['progress_m']:.3f} m",flush=True)
    dest.mkdir(parents=True,exist_ok=True)
    report = dict(wheel_planner_lookahead_m=1., camera_preview_radii_m=RADII, design='One closed-loop drive per case and radius.',
        methods=dict(
            study_pass='Hairpins require a legal, clear single-end return. Other courses require clear goal attainment and their native course checks. A pure row additionally requires only correctly sided single-row driving. The transition additionally requires 3 m of uninterrupted survey-matched cross-row driving from station 55 m onward.',
            scoring_scope='Hairpins stop at the first whole-body exit or recording end. Pure one-row drives are scored through the finish-crossing exposure or recording end. Other drives use the whole recording.',
            progress='Hairpins: rear-axle distance traveled; bend: net angular station; fork and transition: maximum station minus start; single-row courses: reported route progress.',
            clearance='Conservative signed lower bounds to physical cone flanges and surveyed row lines from replayed vehicle motion. Nonpositive bounds count as lost clearance.',
            selected_cone_estimates='Per positive command, count each endpoint of selected gates or selected single-row chain once. Near means ahead of the rear axle and within 1.75 m. Fresh age is at most 0.36 s; age zero means updated on this exposure.',
            returning_row='Project surveyed cone centers at 40 mm height through the calibrated RGB lens and measured pan with the detector optical depth range 0.10–5.0 m and positive chassis X. The geometric opportunity ignores occlusion. Match observed points and selected cone estimates to the nearest physical cone within 0.15 m and a 0.05 m advantage over the runner-up. A cross-row gate must match opposite installed rows on a positive drive command; sustained support spans 3 unbroken metres.',
            physical_pan='Recorded shaft angle at exposure, positive left, distinct from the camera command. Search and stopped exposures enter full range and travel only.',
            target_source='Counts from the controller before curvature bias and motion prediction. A short target has measured radius at least one micrometre below the request.'),
        runs=runs)
    (dest/'results.json').write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')
    plot(runs,dest)
    plot_single_rows(runs,dest)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('batch',type=Path,nargs='?',default=ROOT/'.local/camera-preview-study')
    parser.add_argument('--historical',type=Path,default=ROOT/'.local/uturn-lookahead-study')
    parser.add_argument('--output-dir',type=Path,default=DEST)
    parser.add_argument('--cases',nargs='+',choices=CASES,default=list(CASES))
    opts = parser.parse_args()
    compare(opts.batch,opts.output_dir,opts.cases,opts.historical)
