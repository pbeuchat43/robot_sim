# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Compare causal gravity-initialization treatments on fixed recorded controller inputs."""
import argparse
from collections import Counter, defaultdict
from concurrent.futures import ProcessPoolExecutor
from copy import copy
import hashlib
import json
import math
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(ROOT / 'autonomy'))
from recorded_schema import decode_record
from _installed_policy import package_directory
from motion_filter import MotionFilter, rear_signed_speed

MANIFESTS = ('unified-native-intermediate.json', 'unified-native-results.json')
MARKER_FREE = ('gated_forward_all', 'gated_reversal_all')
MODES = ('raw', 'screened', 'mask_g1', 'mask_g0_g2', 'gated_g0_g2', *MARKER_FREE)
WINDOW = range(5)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def delta(before, now):
    x, y = now[0] - before[0], now[1] - before[1]
    c, s = math.cos(before[2]), math.sin(before[2])
    return [c*x+s*y, -s*x+c*y, math.remainder(now[2]-before[2], 2*math.pi)]


def compose(pose, step):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return [pose[0]+c*step[0]-s*step[1], pose[1]+s*step[0]+c*step[1], pose[2]+step[2]]


def decision(filter_, mode, offset, row, command, points):
    args = (row['stereo_timestamp_ns'], command, row.get('chassis_imu_samples',row['imu_samples']), points)
    raw = row['vo']
    masked = (mode == 'mask_g1' and offset == 1 or mode == 'mask_g0_g2' and offset in (0, 1, 2))
    unsupported_probe = False
    reason, witness_x, prior_x, native_x = 'ordinary_source', None, None, None
    if mode in MARKER_FREE or mode == 'gated_g0_g2' and offset in (0, 1, 2):
        # Probe on copies. update replaces state/point arrays and never mutates old ones.
        ordinary = copy(filter_).update(raw, *args)
        prior = ordinary['prior_delta']
        if ordinary['source'] == 'native' and prior is not None:
            native = raw['delta']
            native_x, prior_x = (rear_signed_speed(d, 1.) for d in (native, prior))
            if mode in MARKER_FREE:
                reason = 'prior_forward_under_1cm' if prior_x <= .01 else 'native_signed_rear_nonnegative'
                size_change = mode == 'gated_forward_all' and abs(native_x-prior_x) > .020
                suspect = prior_x > .01 and (native_x < 0 or size_change)
            else:
                suspect = math.dist(native[:2], prior[:2]) > .020
            if suspect:
                # Force rejection only if the actual existing bridge can deliver a supported
                # estimate. An unsuccessful optional probe leaves real state untouched.
                probe = copy(filter_).update({'valid':False}, *args)
                unsupported_probe = probe['source'] != 'cone_gyro'
                reason = probe['reason'] if unsupported_probe else 'witness_does_not_confirm'
                if probe['cone_delta'] is not None:
                    witness_x = rear_signed_speed(probe['cone_delta'], 1.)
                if not unsupported_probe:
                    witness = probe['cone_delta']
                    if mode in MARKER_FREE:
                        masked = (witness_x > .01 and (native_x < 0 or
                                  (native_x-prior_x)*(native_x-witness_x) > 0
                                  and abs(native_x-witness_x) > .020))
                    else:
                        masked = math.dist(native[:2], witness[:2]) > .020
    delivered = filter_.update({'valid':False} if masked else raw, *args)
    diagnostic = dict(reason='rejected' if masked else reason,prior_signed_rear_m=prior_x,
                      native_signed_rear_m=native_x,cone_signed_rear_m=witness_x)
    return delivered, bool(masked), unsupported_probe, diagnostic


def read_run(job):
    cohort, entry = job
    folder = ROOT / entry['run']
    logfile = folder / 'frames.jsonl'
    signature = digest(logfile)
    if signature != entry['log_sha256']:
        raise ValueError(f"Log hash differs at {logfile}")
    filters, counts = {}, {m:Counter() for m in MODES}
    steady = {m:[] for m in MODES}
    record = []
    maneuvers = {m:defaultdict(list) for m in MODES}
    changed = {m:Counter() for m in MODES}
    extremes = {m:None for m in MODES}
    signed_truth = Counter()
    wrong_sign = {m:Counter() for m in MODES}
    residual_reasons = Counter()
    largest_negative = {m:None for m in MODES}
    residuals = []
    last_speed = 0.
    gravity = None
    last_pose = None
    last_command = dict(speed_m_per_s=0., steering_rad=0.)
    max_replay_error = 0.
    settings = entry['settings']
    if (settings['fps'],settings['speed_m_per_s'],settings['adaptive'],settings['plant']) != (30,1.,False,'limited'):
        raise ValueError('Unexpected speed, frame rate or plant for the physical envelope')
    fps = settings['fps']
    screen_verified = entry.get('screen_verified',True)
    for line in logfile.open():
        row = decode_record(line)
        n, raw, logged = row['sequence'], row['vo'], row.get('motion_used',{})
        if abs(row['command']['steering_rad']) > .45+1e-8 or not 0. <= row['command']['speed_m_per_s'] <= 1.:
            raise ValueError('A logged command exceeded the scored forward-motion envelope')
        if not filters:
            filters['screened'] = MotionFilter(1/fps, row['imu_calibration'])
            filters.update({m:copy(filters['screened']) for m in MARKER_FREE})
        if gravity is None and raw['gravity_rig_m_per_s2'] is not None:
            gravity = n
            filters.update({m:copy(filters['screened']) for m in MODES[2:] if m not in MARKER_FREE})
        offset = None if gravity is None else n-gravity
        # Preserve detector freshness at the instant the live filter ran.
        points = row['observations'] if logged.get('fresh_cones',row['input_fresh']) else []
        steps = {'raw':('native' if raw['valid'] else 'stop', raw['delta'] if raw['valid'] else None, False)}
        evidence = {}
        for mode, filter_ in filters.items():
            used, forced, unsupported, witness_info = decision(filter_, mode, offset, row, last_command, points)
            if mode == 'gated_reversal_all':
                sign_check = witness_info
            if unsupported:
                counts[mode]['optional_probe_unsupported'] += 1
            if mode == 'screened' and screen_verified:
                if used['source'] != logged['source'] or used['reason'] != logged['reason']:
                    raise ValueError(f'Screened replay diverged at {folder.name} frame {n}')
                if used['valid']:
                    max_replay_error = max(max_replay_error, math.dist(used['delta'], logged['delta']))
            steps[mode] = used['source'], used['delta'], forced
            if offset in WINDOW:
                evidence[mode] = [used['source'], used['reason'], len(used['cone_pairs']), forced]
        if gravity is None:
            steps.update({m:steps['screened'] for m in MODES[2:] if m not in MARKER_FREE})
        if last_pose is not None:
            truth = delta(last_pose, row['truth_xy_yaw'])
            native = steps['raw'][1]
            true_forward=rear_signed_speed(truth,1.)
            signed_truth['rear_forward_over_1mm' if true_forward>.001 else
                         'rear_reverse_over_1mm' if true_forward<-.001 else 'rear_within_1mm_of_zero']+=1
            maneuver_groups=[]
            if abs(truth[2])*fps > .25:
                maneuver_groups.append('turn')
            if (row['plant']['speed_m_per_s']-last_speed)*fps < -.5:
                maneuver_groups.append('braking')
            if math.hypot(*truth[:2]) < .001:
                maneuver_groups.append('under_1mm_true_travel')
            for mode,(source,step,forced) in steps.items():
                count = counts[mode]
                count['frames'] += 1
                count['source_'+source] += 1
                count['forced_rejections'] += forced
                if step is not None:
                    if true_forward > .01:
                        estimated_forward=rear_signed_speed(step,1.)
                        if estimated_forward < 0:
                            magnitude=-estimated_forward
                            bucket='under_1mm' if magnitude<.001 else '1_to_5mm' if magnitude<.005 else 'at_least_5mm'
                            wrong_sign[mode][bucket] += 1
                            if largest_negative[mode] is None or estimated_forward < largest_negative[mode]['estimated_rear_m']:
                                largest_negative[mode] = dict(run=entry['run'],sequence=n,offset_from_g=offset,
                                    estimated_rear_m=estimated_forward,true_rear_m=true_forward)
                            if mode == 'gated_reversal_all':
                                residual_reasons[sign_check['reason']] += 1
                        if mode=='gated_reversal_all' and offset in WINDOW and step[0]<0:
                            residuals.append(dict(offset=offset,sequence=n,base_x_m=step[0],truth_base_x_m=truth[0],
                                                  delivered_signed_rear_m=estimated_forward,source=source,**sign_check))
                    err = np.subtract(step, truth)
                    steady[mode].append(err)
                    screened=steps['screened'][1]
                    for group in maneuver_groups:
                        maneuvers[mode][group].append((*err,source=='cone_gyro'))
                    if screened is not None and math.dist(screened,step)>1e-9:
                        dif=math.hypot(*err[:2])-math.dist(screened[:2],truth[:2])
                        ch = changed[mode]
                        ch['steps'] += 1
                        if dif > 0 and (extremes[mode] is None or dif > extremes[mode]['error_increase_m']):
                            extremes[mode] = dict(run=entry['run'],sequence=n,error_increase_m=dif,
                                                  screened_m=math.dist(screened[:2],truth[:2]),candidate_m=math.hypot(*err[:2]))
                        ch['screened_error_under_1cm']+=math.dist(screened[:2],truth[:2])<.01
                        ch['planar_worse_over_1mm']+=dif>.001
                        ch['planar_better_over_1mm']+=dif<-.001
                        ch['at_g_through_g3']+=offset in (0,1,2,3)
                        for group in maneuver_groups:
                            ch['in_'+group] += 1
                    if native is not None and source=='cone_gyro':
                        count['substituted'] += 1
                        raw_err = math.dist(native[:2], truth[:2])
                        difference = math.hypot(*err[:2]) - raw_err
                        count['worse_planar_by_over_1mm'] += difference > .001
                        count['better_planar_by_over_1mm'] += difference < -.001
                        count['substituted_raw_error_under_1cm'] += raw_err < .01
                if source=='stop' and steps['screened'][0]!='stop':changed[mode]['extra_missing']+=1
                if source=='stop' and count['source_stop']==1:
                    count['first_stop_sequence'] = n
            if offset in WINDOW:
                record.append(dict(offset=offset,truth=truth,steps={m:v[1] for m,v in steps.items()},evidence=evidence))
        last_command, last_pose = row['command'], row['truth_xy_yaw']
        last_speed = row['plant']['speed_m_per_s']
    totals={}
    for mode, values in steady.items():
        array = np.asarray(values)
        totals[mode] = (np.sum(array**2,axis=0).tolist(),len(array))
    maneuvers={m:{g:(len(a),np.sum(np.asarray(a)[:,:3]**2,axis=0).tolist(),int(np.sum(np.asarray(a)[:,3])))
                  for g,a in groups.items()} for m,groups in maneuvers.items()}
    return dict(largest_negative=largest_negative,residual_reasons=residual_reasons,signed_truth=signed_truth,wrong_sign=wrong_sign,sign_only_window_residuals=residuals,worst_degradation=extremes,changed=changed,maneuvers=maneuvers,screen_verified=screen_verified,cohort=cohort,case=entry['case'],run=entry['run'],log_sha256=signature,
                first_gravity_sequence=gravity,window=record,counts=counts,totals=totals,
                max_recorded_screen_replay_delta_difference=max_replay_error)


def stats(errors):
    if not errors:
        return dict(delivered=0)
    a=np.asarray(errors)
    norms=np.linalg.norm(a[:,:2],axis=1)
    return dict(delivered=len(a),signed_mean_xy_m_yaw_rad=a.mean(axis=0).tolist(),
                rms_xy_m_yaw_rad=np.sqrt((a*a).mean(axis=0)).tolist(),
                max_abs_xy_m_yaw_rad=np.max(abs(a),axis=0).tolist(),
                planar_rms_m=float(np.sqrt(np.mean(norms**2))),planar_max_m=float(max(norms)))


def summary(runs, mode):
    by_offset=defaultdict(list)
    sources=defaultdict(Counter)
    reversals=defaultdict(int)
    endpoint=[]
    worse_cases=[]
    counts=Counter()
    squares=np.zeros(3); n=0
    for run in runs:
        counts.update({k:v for k,v in run['counts'][mode].items() if k!='first_stop_sequence'})
        sums,valid=run['totals'][mode]; squares+=sums; n+=valid
        estimate,truth_pose=[0.]*3,[0.]*3
        complete=True
        for frame in run['window']:
            k=frame['offset']; truth=frame['truth']; step=frame['steps'][mode]
            src=frame['evidence'][mode][0] if mode!='raw' else ('native' if step is not None else 'stop')
            sources[k][src]+=1
            if step is not None:
                by_offset[k].append(np.subtract(step,truth))
                reversals[k]+=int(truth[0]>.01 and step[0]<0)
            if k<=3:
                truth_pose=compose(truth_pose,truth)
                if step is None:complete=False
                elif complete:estimate=compose(estimate,step)
        if complete and len(run['window'])>=4:
            residual=np.subtract(estimate,truth_pose)
            endpoint.append(residual)
            worse_cases.append((float(np.linalg.norm(residual[:2])),run['run']))
    changes=Counter()
    buckets={}
    for g in ('turn','braking','under_1mm_true_travel'):
        parts=[r['maneuvers'][mode][g] for r in runs if g in r['maneuvers'][mode]]
        if parts:
            num=sum(p[0] for p in parts); ss=np.sum([p[1] for p in parts],axis=0)
            buckets[g]=dict(delivered=num,bridges=sum(p[2] for p in parts),rms_xy_m_yaw_rad=np.sqrt(ss/num).tolist(),planar_rms_m=math.sqrt(sum(ss[:2])/num))
    for r in runs: changes.update(r['changed'][mode])
    signs = Counter()
    for run in runs:
        signs.update(run['wrong_sign'][mode])
    worse = [r['worst_degradation'][mode] for r in runs if r['worst_degradation'][mode] is not None]
    negatives = [r['largest_negative'][mode] for r in runs if r['largest_negative'][mode] is not None]
    # Midpoint speed on a rear-axle bicycle arc: v * sqrt(1 + (.16 * curvature)^2).
    # A Euclidean increment cannot exceed the traveled midpoint arc length.
    max_step = math.hypot(1.,.5*math.tan(.45))/30.
    estimates = [r['window'][1]['steps'][mode] for r in runs if r['window'][1]['steps'][mode] is not None]
    g1_envelope = dict(midpoint_chord_bound_m=max_step,delivered=len(estimates),
        delivered_above_bound=sum(math.hypot(*v[:2])>max_step+1e-8 for v in estimates),
        min_delivered_forward_axis_m=min(v[0] for v in estimates),max_delivered_lateral_abs_m=max(abs(v[1]) for v in estimates),
        min_real_forward_axis_m=min(r['window'][1]['truth'][0] for r in runs),max_real_midpoint_chord_m=max(math.hypot(*r['window'][1]['truth'][:2]) for r in runs))
    sign_detail = {}
    if mode=='gated_reversal_all':
        sign_detail['retained_reverse_reason_counts']=dict(sum((r['residual_reasons'] for r in runs),Counter()))
    return dict(**sign_detail,g1_physical_envelope=g1_envelope,largest_reverse_when_true_rear_advances_over_1cm=min(negatives,key=lambda x:x['estimated_rear_m'],default=None),
                all_signed_rear_wrong_direction_at_true_forward_over_1cm=dict(signs),largest_planar_degradation_vs_screened=max(worse,key=lambda x:x['error_increase_m'],default=None),
                changes_vs_screened=dict(changes),maneuvers=buckets,post_anchor_counts=dict(counts),full_recording_rms_xy_m_yaw_rad=np.sqrt(squares/n).tolist(),
                full_recording_planar_rms_m=math.sqrt(sum(squares[:2])/n),
                offsets_g_through_g_plus_4=[dict(offset=k,sources=sources[k],wrong_sign_forward_at_truth_over_1cm=reversals[k],
                    **stats(by_offset[k])) for k in WINDOW],
                composed_g_through_g_plus_3=dict(**stats(endpoint),missing_windows=len(runs)-len(endpoint),
                    worst_run=max(worse_cases)[1] if worse_cases else None))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=HERE/'gravity-motion-results.json')
    parser.add_argument('--jobs',type=int,default=6)
    args=parser.parse_args()
    jobs=[]
    for name in MANIFESTS:
        manifest=decode_record((HERE/name).read_text())
        jobs.extend((name,entry) for entry in manifest['new_split']+manifest['new_courses_and_s_controls'])
    if len({r['run'] for _,r in jobs})!=38:
        raise ValueError('Expected 38 distinct primary recordings')
    history_name='split-stereo-imu-results.json'
    history=decode_record((HERE/history_name).read_bytes())
    for group in ('final_trials','diagnostic_serial_repeats'):
        for key, entry in history[group].items():
            folder=ROOT/entry['run']
            settings=decode_record((folder/'setup.json').read_bytes())['settings']
            jobs.append((group,dict(case=key,run=entry['run'],log_sha256=entry['raw_capture_log_sha256'],
                                   settings=settings,screen_verified=False)))
    with ProcessPoolExecutor(max_workers=args.jobs) as pool:
        runs=list(pool.map(read_run,jobs))
    if any(len(r['window'])!=5 or r['max_recorded_screen_replay_delta_difference']>1.e-9 for r in runs):
        raise ValueError('Incomplete gravity window or recorded screen not reproduced')
    details=[]
    for r in runs:
        f=r['window'][1]
        details.append(dict(cohort=r['cohort'],case=r['case'],run=r['run'],frames_sha256=r['log_sha256'],
            g=r['first_gravity_sequence'],raw_g1=f['steps']['raw'],truth_g1=f['truth'],
            screened_g1=f['evidence']['screened'],gated_g1=f['evidence']['gated_g0_g2'],marker_free_g1={m:f['evidence'][m] for m in MARKER_FREE},
            sign_only_window_residuals=r['sign_only_window_residuals'],
            forced_window_stops=[dict(mode=m,offset=f['offset'],reason=e[1],pairs=e[2]) for f in r['window'] for m,e in f['evidence'].items() if e[0]=='stop' and e[1]!='manual_restart_required'],
            first_post_anchor_stop={m:r['counts'][m].get('first_stop_sequence') for m in MODES if r['counts'][m].get('first_stop_sequence')}))
    primary,history=runs[:38],runs[38:]
    report=dict(schema=1,method='Fixed recorded trajectory, raw native increments, prior issued commands, fresh detections and interval IMU samples. Truth scores previous-base-frame midpoint translation and yaw only after each decision. First gravity at g is observable at capture g. No policy closed-loop or native tracker reruns.',
        treatments=dict(raw='Unmodified valid native increment.',screened='Existing MotionFilter and stateful reacquisition, reproduced from inputs.',
            mask_g1='At g+1 withhold native and apply the existing supported cone/command/gyro bridge; all other increments use its usual confirmation and latch rules.',
            mask_g0_g2='Withhold native at g through g+2. Same supported bridge, two-confirmation reacquisition, budget and persistent latch.',
            gated_g0_g2='Only at g through g+2, withhold otherwise accepted native if its planar distance from BOTH causal command/gyro prior and corroborating cone/gyro estimate exceeds 0.020 m. Unsupported witnesses defer to the ordinary screen. Existing bridge and confirmation follow.',
            gated_forward_all='No gravity signal. On every frame compare signed rear-axle forward displacement, using midpoint displacement and yaw. If command/gyro and independent cone translation under the same gyro each exceed +1 cm, reject an otherwise accepted negative native step, or reject when native differs from both by >2 cm in the same direction. Only substitute when actual existing bridge passes all support and budget checks. On a failed optional probe use the ordinary source.',
            gated_reversal_all='Same all-frame positive support and bounded bridge as gated_forward_all, but optional rejection only for a strictly negative signed native rear-axle displacement.'),
        validation='Primary: 19 intermediate and 19 final drives. Separate historical validation: 14 archived split trials and 2 serial repeats. All 38 primary ordinary screened replays reproduce the logged source and delta within 1e-9. For historical raw logs, the screen is reconstructed with recorded input_fresh.',
        physical_scope='All recordings commanded only 0 to 1 m/s and at most 0.45 rad steer in the 30 Hz limited bicycle plant. The axle midpoint speed bound is 1 m/s times hypot(1, tan(0.45)/2). The g+1 physical envelope tests displacement magnitude, independent of sign. Signed rear travel uses the projected rear chord. A near-zero estimate can still be grossly inaccurate when the platform advances 3.33 cm per exposure.',
        maneuvers='Real yaw-rate magnitude >0.25 rad/s, true speed derivative <−0.5 m/s², or true midpoint displacement <1 mm. Coverage counts exclude missing motion. All three conditions use truth for scoring only.',
        scoring='Each primary offset has 38 exposures. Each historical offset has 16. Missing output is excluded from numerical errors and counted as stop or missing window. g through g+3 displacements are composed on SE(2) in the pre-g base frame. A worsened substitution raises single-frame planar error by more than 1 mm. A substitution of a raw estimate within 1 cm is counted separately. Full-recording metrics exclude capture 1, which has no preceding pose.',
        limitations='These two cohorts revisit the same courses; the observations are not independent field drives. Commands and pose trajectories stay fixed. Changed commands, native gravity timing, camera-frame repeats, independent wheel odometry and behavior after an actual latched stop are not measured by this replay. All true rear travel was forward or within 1 mm of zero. Actual reverse, wheel slip and uncommanded external motion are untested. Cone matching uses the command prior and same gyro, so the two translations are corroborating estimates with shared inputs. Weak visual evidence may agree with a bad native step. A later confirmation frame without support could still cause a stop after an optional rejection. The 2 cm innovation threshold is exploratory.',
        true_signed_rear_intervals={key:dict(sum((r['signed_truth'] for r in group),Counter()))
                                    for key,group in [('primary_38',primary),('historical_16',history)]},
        code_sha256=digest(Path(__file__)),filter_sha256=digest(package_directory()/'motion_filter.py'),
        manifests={name:digest(HERE/name) for name in (*MANIFESTS,history_name)},summary={m:summary(primary,m) for m in MODES},
        historical_validation={m:summary(history,m) for m in MODES},recordings=details)
    args.output.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')


if __name__=='__main__':
    main()
