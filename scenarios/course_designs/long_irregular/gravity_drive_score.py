# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Score matched closed-loop, calibrated VIO drives. Manifest paths are relative to robot_sim.

Each pairs entry contains case, baseline, candidate and optional scope ("full" or "window")
and repeat_of (the original case name). A previous output can also serve as the manifest.
Version 1 is the baseline and version 2 the candidate. Use --allow-partial to score a
completed prefix of an interrupted log. The independent route scorer runs in a temporary
directory and cannot overwrite a drive's original verification.json.
"""
import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(ROOT/'autonomy'))
from recorded_schema import decode_record
from closed_loop import MID, unit_vector
from gravity_motion_audit import delta
from _installed_policy import package_directory
from motion_filter import MotionFilter, rotate
from plant import Pose
from split_score import Decisions, Scene
from split_sensor import score as score_route
from variable_s import SHUTTLE, SPLIT_REJOIN, course_archive


def sha(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def coverage(count, expected, scope, passed):
    if count < expected:
        return 'partial', None
    return ('window', None) if scope == 'window' else ('full', passed)


def distance_to_path(points, path):
    """Exact distance to the surveyed polyline, with finite end points."""
    path = np.asarray(path)
    segments = np.diff(path, axis=0)
    lengths = np.linalg.norm(segments, axis=1)
    present = lengths > 0
    starts, tangents, lengths = path[:-1][present], segments[present]/lengths[present, None], lengths[present]
    distances = []
    for block in np.array_split(points, max(1, math.ceil(len(points)/32))):
        offsets = block[:,None,:] - starts
        along = np.clip(np.einsum('ijk,jk->ij', offsets, tangents), 0, lengths)
        residual = offsets - along[:,:,None]*tangents
        distances.extend(np.sqrt(np.einsum('ijk,ijk->ij', residual, residual).min(axis=1)))
    return np.array(distances)


def path_deviations(rear, cfg, verdict):
    name = cfg['course']
    paths = course_archive(name)['geometry']['paths']
    if name in SHUTTLE:
        names = ['shuttle']
    elif name in SPLIT_REJOIN:
        occupied = list(dict.fromkeys(item['value'] for item in verdict.get('occupancy', [])))
        # A split has two legal centerlines. Score the occupied branch when unambiguous.
        names = occupied if len(occupied)==1 else ['upper','lower']
    else:
        names = ['remembered']  # Nominal corridor center, also for fixed-offset policies.
    mirror = np.array([1., -1. if cfg.get('mirror_course') else 1.])
    return names, np.minimum.reduce([distance_to_path(rear, np.asarray(paths[k])*mirror) for k in names])


def trajectory_stats(travel, deviations, limit):
    """Integrate over distance so long stationary tails do not dominate the result."""
    if limit <= 0:
        return dict(travel_m=0., rear_centerline_rms_m=None, rear_centerline_peak_m=float(deviations[0]))
    keep = np.r_[True, np.diff(travel)>0]
    stations, errors = travel[keep], deviations[keep]
    cutoff = stations < limit
    stations = np.r_[stations[cutoff], limit]
    errors = np.r_[errors[cutoff], np.interp(limit, travel[keep], deviations[keep])]
    widths = np.diff(stations)
    # Integral of the square of a linearly interpolated lateral error on each chord.
    rms = np.sqrt(np.sum(widths*(errors[:-1]**2+errors[:-1]*errors[1:]+errors[1:]**2)/3) / limit)
    return dict(travel_m=float(limit), rear_centerline_rms_m=float(rms), rear_centerline_peak_m=float(np.max(errors)))


def gate_violation_ranges(rows, poses, rear, cfg, verdict):
    """Locate gate violations in the capture clock shared by the motion and decision logs."""
    if not verdict.get('gate_or_path_violations'):
        return {}
    name = cfg['course']
    scene = Scene(name.rsplit('-',1)[1], 'mirrored' if cfg.get('mirror_course') else 'authored',
                  match_tolerance_m=.15, ambiguity_m=.05, survey=course_archive(name,cfg.get('cone_layout','authored')))
    timeline = Decisions()
    ranges = {}
    for row, pose, station in zip(rows,poses,scene.ref.stations(rear)):
        decision = row['policy']
        if decision['state']=='driving' and row['command']['speed_m_per_s']==0.:
            decision = dict(decision,state='stopped',reason='input_interlock',steering_rad=0.)
        before = timeline.bad.copy()
        seq = row['sequence']
        timeline.observe(scene,decision,Pose(*pose),float(station),seq)
        for kind in timeline.bad-before:
            spans = ranges.setdefault(kind,[])
            if spans and spans[-1][1]==seq-1:
                spans[-1][1]=seq
            else:
                spans.append([seq,seq])
    if dict(timeline.bad)!=verdict['gate_or_path_violations']:
        raise ValueError('Gate violation replay disagrees with the independent route verifier')
    return ranges


def motion_summary(rows):
    gravity = next((r['sequence'] for r in rows if r['vo']['gravity_rig_m_per_s2'] is not None), None)
    window, stops, episodes, reversals = [], [], [], []
    source_counts, rejections, reason_counts = Counter(), Counter(), Counter()
    first_latch = active_bridge = None
    peak_steering = peak_speed = 0.
    peak_steering_seq = peak_speed_seq = None
    previous = None
    for row in rows:
        seq = row['sequence']
        raw = row['vo']
        used = row['motion_used']
        source, command = used['source'], row['command']
        source_counts[source] += 1
        reason_counts[used['reason']] += 1
        rule = used.get('rejection_rule')
        if rule is not None:
            rejections[rule] += 1
        if first_latch is None and used['latched']:
            first_latch = dict(sequence=seq, reason=used['reason'], prior_command=used.get('prior_command'))
        if source == 'cone_gyro':
            if active_bridge is None:
                active_bridge = dict(first_sequence=seq, last_sequence=seq, return_to_native_sequence=None,
                                     start_reason=used['reason'], start_rule=rule,
                                     relative_to_g=seq-gravity if gravity is not None else None)
                episodes.append(active_bridge)
            active_bridge['last_sequence'] = seq
        elif active_bridge is not None:
            if source == 'native':
                active_bridge['return_to_native_sequence'] = seq
            else:
                active_bridge['end_reason'] = used['reason']
            active_bridge = None
        truth = delta(previous['truth_xy_yaw'], row['truth_xy_yaw']) if previous else None
        raw_value = raw['delta'] if raw['valid'] else None
        used_value = used['delta'] if used['valid'] else None
        steer_step = speed_step = None
        if previous:
            last_command = previous['command']
            steer_step = math.degrees(command['steering_rad'] - last_command['steering_rad'])
            speed_step = command['speed_m_per_s'] - last_command['speed_m_per_s']
            if abs(steer_step) > peak_steering:
                peak_steering, peak_steering_seq = abs(steer_step), seq
            if abs(speed_step) > peak_speed:
                peak_speed, peak_speed_seq = abs(speed_step), seq
            if last_command['speed_m_per_s']>0 and command['speed_m_per_s']==0:
                cause = ('detector_interlock' if not row['input_fresh'] else
                         'motion_interlock' if not used['valid'] else 'planner')
                stops.append(dict(sequence=seq, attribution=cause, policy_reason=row['policy']['reason'],
                                  motion_reason=used['reason'], input_fresh=row['input_fresh'], motion_valid=used['valid']))
        reverse = truth is not None and truth[0]>0 and raw_value is not None and raw_value[0]<-.05
        if reverse or gravity is not None and abs(seq-gravity)<=3:
            sample = dict(sequence=seq, relative_to_g=seq-gravity if gravity is not None else None, raw_delta=raw_value,
                          used_delta=used_value, truth_delta=truth, source=source, reason=used['reason'], rejection_rule=rule,
                          confirmations=used['native_confirmations'], latched=used['latched'], fresh=row['input_fresh'],
                          cone_matches=len(used.get('cone_pairs',[])), issued_steering_step_deg=steer_step,
                          speed_step_m_per_s=speed_step, command=command, policy_reason=row['policy']['reason'])
            for label, value in [('raw',raw_value),('used',used_value)]:
                sample[label+'_displacement_error_m'] = math.dist(value[:2], truth[:2]) if truth and value else None
            if reverse:
                reversals.append(sample)
            if gravity is not None and abs(seq-gravity)<=3:
                window.append(sample)
        previous = row
    return dict(first_gravity_sequence=gravity, gravity_window=window, native_large_reverse_events=reversals,
                source_counts=dict(source_counts), motion_reason_counts=dict(reason_counts), rejection_rule_counts=dict(rejections),
                bridge_episodes=episodes, first_latch=first_latch, stops_after_motion=stops,
                peak_steering_step_deg=peak_steering, peak_steering_step_sequence=peak_steering_seq,
                peak_speed_step_m_per_s=peak_speed, peak_speed_step_sequence=peak_speed_seq)


def witness_availability(previous, row, state):
    """Report mutually isolated observations even when fewer than three survive."""
    prior=state['prior_delta']
    fresh=[r['motion_used']['fresh_cones'] for r in (previous,row)]
    last,now=[np.array(r['observations'] if ok else []).reshape(-1,2) for ok,r in zip(fresh,(previous,row))]
    rotated=np.array([rotate(*p,prior[2]) for p in now]).reshape(-1,2)
    distances=np.linalg.norm(last[:,None,:]-(rotated+prior[:2])[None,:,:],axis=2)
    pairs=[]
    if min(distances.shape)>=2:
        for i,j in enumerate(np.argmin(distances,axis=1)):
            row_d=np.sort(distances[i])
            col_d=np.sort(distances[:,j])
            if (i==np.argmin(distances[:,j]) and row_d[0]<=.13
                    and row_d[1]-row_d[0]>=.065 and col_d[1]-col_d[0]>=.065):
                pairs.append(dict(previous_index=i,current_index=int(j),prior_residual_m=float(row_d[0]),
                                  observed_translation_m=(last[i]-rotated[j]).tolist()))
    pts=last[[p['previous_index'] for p in pairs]]
    spread=float(np.linalg.norm(pts[:,None,:]-pts[None,:,:],axis=2).max()) if len(pts)>1 else None
    return dict(capture_sequences=[previous['sequence'],row['sequence']],fresh_for_screening=fresh,
                raw_observations=[len(r['observations']) for r in (previous,row)],fresh_observations=[len(last),len(now)],
                prior_delta=prior,mutually_isolated_pairs=pairs,maximum_previous_pair_separation_m=spread,
                accepted_bridge_pairs=len(state['cone_pairs']))


def fixed_input_comparison(rows, fps, recorded_mode):
    """Replay both filter versions with each original closed-loop exposure and prior command."""
    modes = ('screened-legacy','screened')
    filters = [MotionFilter(1/fps,rows[0]['imu_calibration'],mode=mode) for mode in modes]
    prior_command = dict(speed_m_per_s=0.,steering_rad=0.)
    previous = None
    first_latches = [None,None]
    events, gravity_starts = [], []
    different_sources = different_deltas = 0
    first_changed_delta = None
    for row in rows:
        seq = row['sequence']
        applied = row['motion_used']
        points = row['observations'] if applied['fresh_cones'] else []
        samples = row.get('chassis_imu_samples',row['imu_samples'])
        states = [f.update(row['vo'],row['stereo_timestamp_ns'],prior_command,samples,points) for f in filters]
        if states[1]['first_gravity_sequence']==seq:
            gravity_starts.append(seq)
        replay = states[modes.index(recorded_mode)]
        if any(replay.get(k)!=applied.get(k) for k in ('delta','source','reason','latched','rejection_rule')):
            raise ValueError(f'{recorded_mode} disagrees with recorded motion at sequence {seq}')
        different_sources += states[0]['source']!=states[1]['source']
        different_deltas += states[0]['delta']!=states[1]['delta']
        if first_changed_delta is None and states[0]['delta']!=states[1]['delta']:
            first_changed_delta = seq
        for i, state in enumerate(states):
            if state['latched'] and first_latches[i] is None:
                first_latches[i]=dict(sequence=seq,reason=state['reason'])
        if states[1]['rejection_rule']:
            truth = delta(previous['truth_xy_yaw'],row['truth_xy_yaw'])
            g = seq-1 if states[1]['rejection_rule']=='gravity_g_plus_1' else states[1]['first_gravity_sequence']
            event = dict(sequence=seq,reference_gravity_capture=g,relative_to_g=seq-g if g is not None else None,
                         rule=states[1]['rejection_rule'],truth_delta=truth)
            if states[1]['reason']=='insufficient_recovery_support':
                event['witness_availability']=witness_availability(previous,row,states[1])
            for version,state in zip(('v1','v2'),states):
                value=state['delta']
                event[version]=dict(delta=value,source=state['source'],reason=state['reason'],
                                    translation_error_m=math.dist(value[:2],truth[:2]) if value else None)
            events.append(event)
        previous, prior_command = row, row['command']
    return dict(v2_gravity_episode_starts=gravity_starts, v2_rule_events=events,
                first_changed_delivered_delta_sequence=first_changed_delta, different_source_frames=different_sources,
                different_delivered_delta_frames=different_deltas,
                first_latch=dict(v1=first_latches[0],v2=first_latches[1]))


def validate_pair(first, second):
    """Permit only the selected motion treatment and the administrative timeout to differ."""
    a, b = (dict(s['settings']) for s in (first, second))
    for cfg in (a,b):
        cfg.setdefault('cone_layout', 'authored')
        cfg.pop('vio_motion', None)
        cfg.pop('timeout', None)
    mismatches = sorted(k for k in a.keys()|b.keys() if a.get(k)!=b.get(k))
    if mismatches:
        raise ValueError('unmatched drive settings: '+', '.join(mismatches))
    for key in ('policy_sha256','effective_imu_profile_sha256','spawn_base_xy_yaw','engine','isaac_version','robot_sim_commit'):
        if first[key] != second[key]:
            raise ValueError('unmatched '+key)
    def assets(setup):
        return {k:v for k,v in setup['source_sha256'].items() if k.endswith(('.usda','.usdc','.usd','.json','.gz'))}
    if assets(first) != assets(second):
        raise ValueError('unmatched scene, rig, or survey assets')
    for source in ('autonomy/drive.py','autonomy/render_drive.py','autonomy/motion_filter.py','autonomy/odometry.py',
                   'autonomy/plant.py','autonomy/camera_setup.py','autonomy/policy.py','perception/adapter.py'):
        if first['source_sha256'][source]!=second['source_sha256'][source]:
            raise ValueError('unmatched runtime source '+source)
    for key in first['source_sha256'].keys() | second['source_sha256'].keys():
        if key.startswith('cone_policy/') and first['source_sha256'].get(key) != second['source_sha256'].get(key):
            raise ValueError('unmatched runtime source '+key)
    return a


def read_drive(folder, setup, allow_partial, scope):
    cfg = setup['settings']
    expected = cfg['frames']
    rows = []
    prefix_digest = hashlib.sha256()
    with (folder/'frames.jsonl').open('rb') as log:
        for line in log:
            if not line.endswith(b'\n') and allow_partial:
                break
            row = decode_record(line)
            if row['sequence'] != len(rows)+1:
                raise ValueError(f'{folder}: noncontiguous frame {row["sequence"]}')
            rows.append(row)
            prefix_digest.update(line)
    if len(rows)<2 or len(rows)>expected or len(rows)!=expected and not allow_partial:
        raise ValueError(f'{folder}: expected {expected} frames, found {len(rows)}')
    with TemporaryDirectory() as work:
        tmp=Path(work)
        (tmp/'setup.json').symlink_to(folder/'setup.json')
        if len(rows)==expected:
            (tmp/'frames.jsonl').symlink_to(folder/'frames.jsonl')
        else:
            with (tmp/'frames.jsonl').open('w') as stream:
                for row in rows:
                    stream.write(json.dumps(row,separators=(',',':'))+'\n')
        verdict=score_route(tmp, expected, cfg['fps'], cfg['course'])
    kind, strict_pass=coverage(len(rows),expected,scope,verdict['passed'])
    poses=np.asarray([r['truth_xy_yaw'] for r in rows])
    rear=poses[:,:2]-MID*unit_vector(poses[:,2])
    travel=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(rear,axis=0),axis=1))]
    names, deviations=path_deviations(rear,cfg,verdict)
    route_keys=('max_station_m','end_station_m','start_station_m','final_station_m','furthest_station_m',
                'branch_authored','branch_driver_relative','occupancy','near_planned_branches','gate_or_path_violations',
                'supported_outer_merge','completed_round_trip','completed_turns','visits','unfinished_visit','max_outward_m',
                'first_reacquired_physical_bilateral','longest_continuous_cross_row_drive_after_55m','one_row_29_to_49m',
                'minimum_swept_body_to_cone_flange_m','minimum_swept_outer_row_margin_m','minimum_swept_divider_margin_m',
                'minimum_swept_row_margin_m','sampled_row_intersection','peak_fork_command_step_deg','peak_merge_command_step_deg')
    route_keys += ('first_stop_after_motion','first_stop_after_driving','first_stop_before_final_4m','last_reason',
                   'first_violation_station_m','first_flange_contact','signed_lateral_error_by_phase')
    result=dict(run=str(folder.relative_to(ROOT) if folder.is_relative_to(ROOT) else folder), frames=len(rows),
                planned_frames=expected, coverage=kind, strict_course_pass=strict_pass,
                scored_frame_bytes_sha256=prefix_digest.hexdigest(), setup_sha256=sha(folder/'setup.json'),
                filter_version=setup['motion_filter_version'], mode=setup['effective_vio_motion'],
                native_verifier_checks=verdict['checks'], route={k:verdict[k] for k in route_keys if k in verdict},
                path_reference=names, path=trajectory_stats(travel,deviations,travel[-1]),motion=motion_summary(rows),
                fixed_input_filter_comparison=fixed_input_comparison(rows,cfg['fps'],setup['effective_vio_motion']))
    if cfg['course'] in SPLIT_REJOIN:
        result['route']['gate_violation_capture_ranges']=gate_violation_ranges(rows,poses,rear,cfg,verdict)
    initial={k:rows[0][k] for k in ('truth_xy_yaw','camera_calibration','imu_calibration','imu_samples','plant')}
    return result, travel, deviations, initial


def paired(entry, allow_partial):
    folders=[(ROOT/entry[k]).resolve() for k in ('baseline','candidate')]
    setups=[decode_record((folder/'setup.json').read_text()) for folder in folders]
    settings=validate_pair(*setups)
    if [(s['motion_filter_version'],s['effective_vio_motion']) for s in setups] != [(1,'screened-legacy'),(2,'screened')]:
        raise ValueError(f'{entry["case"]}: expected baseline version 1 and candidate version 2')
    scope=entry.get('scope','full')
    if scope not in ('full','window'):
        raise ValueError(f'unknown scope {scope}')
    baseline, candidate=[read_drive(f,s,allow_partial,scope) for f,s in zip(folders,setups)]
    if baseline[3] != candidate[3]:
        raise ValueError(f'{entry["case"]}: actual initial pose, calibration, plant or IMU samples differ')
    a,b=baseline[0],candidate[0]
    common=min(baseline[1][-1],candidate[1][-1])
    matched=[trajectory_stats(travel,deviations,common) for _,travel,deviations,_ in (baseline,candidate)]
    def difference(x,y):
        return None if x is None or y is None else y-x
    placement=course_archive(settings['course'],settings['cone_layout'])['placements'][settings['course'].rsplit('-',1)[1]]
    return dict(case=entry['case'], repeat_of=entry.get('repeat_of'), settings=settings, initial_truth_xy_yaw=baseline[3]['truth_xy_yaw'],
                physical_cones=len(placement['cones']), policy_sha256=setups[0]['policy_sha256'],
                recorded_motion_filter_sha256=setups[0]['source_sha256'].get('cone_policy/motion_filter.py', setups[0]['source_sha256']['autonomy/motion_filter.py']),
                baseline=a,candidate=b,common_distance_m=float(common),common_distance_centerline=dict(baseline=matched[0],candidate=matched[1]),
                candidate_minus_baseline=dict(travel_m=b['path']['travel_m']-a['path']['travel_m'],
                    common_distance_centerline_rms_m=difference(matched[0]['rear_centerline_rms_m'],matched[1]['rear_centerline_rms_m']),
                    peak_steering_step_deg=b['motion']['peak_steering_step_deg']-a['motion']['peak_steering_step_deg'],
                    swept_flange_margin_m=difference(a['route']['minimum_swept_body_to_cone_flange_m'],b['route']['minimum_swept_body_to_cone_flange_m'])))


def group_summary(pairs):
    summaries = {}
    names = {p['case']:p for p in pairs}
    for p in pairs:
        layout = p['settings']['cone_layout']
        if p['repeat_of'] is not None:
            original = names.get(p['repeat_of'])
            def driving_settings(case):
                return {k:v for k,v in case['settings'].items() if k not in ('record_camera','record_stereo')}
            if original is None or driving_settings(original)!=driving_settings(p) or original['case']==p['case']:
                raise ValueError(f'{p["case"]}: repeat has no matching original condition')
        group = layout + ('_repeat' if p['repeat_of'] else '_primary')
        summaries.setdefault(group, []).append(p)
    result = {}
    for group, members in summaries.items():
        outcomes = Counter()
        rule_events = {}
        for member in members:
            a,b = (member[arm]['strict_course_pass'] for arm in ('baseline','candidate'))
            outcome = 'partial_or_window' if None in (a,b) else {
                (True,True):'both_pass',(False,False):'both_fail',
                (True,False):'only_v1_passes',(False,True):'only_v2_passes'}[a,b]
            outcomes[outcome] += 1
            for arm in ('baseline','candidate'):
                for event in member[arm]['fixed_input_filter_comparison']['v2_rule_events']:
                    rule_events.setdefault(event['rule'], []).append(event)
        compared = {}
        for rule, events in rule_events.items():
            available = [(e['v1']['translation_error_m'], e['v2']['translation_error_m']) for e in events
                         if e['v1']['translation_error_m'] is not None and e['v2']['translation_error_m'] is not None]
            differences = [b-a for a,b in available]
            compared[rule]=dict(events=len(events),both_valid=len(available),
                v2_smaller_by_over_1um=sum(v < -1e-6 for v in differences),
                within_1um=sum(abs(v)<=1e-6 for v in differences),v2_larger_by_over_1um=sum(v>1e-6 for v in differences),
                median_v1_translation_error_m=float(np.median([a for a,b in available])) if available else None,
                median_v2_translation_error_m=float(np.median([b for a,b in available])) if available else None)
        result[group]=dict(cases=[p['case'] for p in members], paired_strict_verdicts=dict(outcomes),
                           same_input_veto_translation_error=compared)
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('manifest',type=Path)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--allow-partial',action='store_true',help='Score complete records in interrupted files; never award a strict course pass.')
    args=parser.parse_args()
    manifest=decode_record(args.manifest.read_text())
    entries=manifest['inputs'] if 'inputs' in manifest else manifest['pairs']
    if not entries or len(set(p['case'] for p in entries))!=len(entries):
        parser.error('expected distinct case names')
    paths=[str((ROOT/p[k]).resolve()) for p in entries for k in ('baseline','candidate')]
    if len(paths)!=len(set(paths)):
        parser.error('each live drive must be unique')
    pairs=[paired(p,args.allow_partial) for p in entries]
    report=dict(protocol='Fresh closed-loop trajectories compare screened-legacy v1 and screened v2. The independent verifier checks actuator replay, physical swept clearance, and course-specific completion. Rear-axle distance to the nominal surveyed centerline uses finite segments including their end points. RMS is weighted by traveled distance. Common-distance results end at the shorter actual rear-axle travel. g denotes first reported native gravity in each drive. Raw reversals require a native-valid forward increment below -0.05 m during true forward motion. Stop attribution identifies the command interlock or planner that issued a zero-speed command. Downstream paths and detections can diverge between drives. Each fixed-input comparison runs both filters over one original drive using the recorded native increments, IMU, fresh cone observations and issued command history. The original filter must reproduce its logged decisions. Counterfactuals measure the direct effect on delivered motion, with no alternative trajectory or route verdict inferred.',
                scorer_sha256=sha(Path(__file__)),replay_motion_filter_sha256=sha(package_directory()/'motion_filter.py'),
                inputs=entries,group_summary=group_summary(pairs),pairs=pairs)
    args.output.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')


if __name__=='__main__':
    main()
