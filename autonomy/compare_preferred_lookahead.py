#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Compare paired closed-loop Isaac drives using actual targets, actuator logs, and surveyed courses."""
import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import tomllib

from recorded_schema import current_profile_bytes

import numpy as np

from compare_camera_preview import lines, read, route_score
from compare_uturn_lookaheads import analyze as score_turn, matched_conditions
from courses import get_course
from evaluate import RADIUS_M, SurveyProjection, course_progress, score_speed_trial
from policy_parameters import recorded_parameter_file
from run_preferred_lookahead import CASES, MODES, arguments
from split_score import Scene
from split_sensor import fixture_clearances, motion_samples
from stress_series.shuttle import ShuttleClearance, ShuttleProgress
from variable_s import ROOT, SReference, course_archive, course_scene
from verify_policy import validate_boundary_history, validate_decision

DEST = ROOT/'docs/preferred-lookahead-study'
NAMES = dict(east='East U-turn', west='West U-turn', bend='Ordinary bend', fork='Mirrored fork',
             transition='Returning second row', **{'single-row-left':'Pure left row', 'single-row-right':'Pure right row',
             'single-row-irregular':'Irregular right row', 'fork-gap3':'Irregular fork entrance', 'fork-gap3-approach':'Fork, 3.04 m gap ahead',
             'full-s-gap3':'Full S with a 3.54 m gap', 's-gap3-approach':'S gap, short pilot', 's-gap3-extended':'S, 3.54 m gap ahead', 'round-trip':'Full two-ended shuttle', 'circuit-2mps':'Circuit at 2 m/s, two laps'})


def first_crossing(station, target):
    hit = np.flatnonzero(station >= target)
    return int(hit[0]) if len(hit) else None


def ordinary_goal_capture(case, cfg, rows):
    pose = np.array([r['truth_xy_yaw'] for r in rows])
    x, y, yaw = pose.T
    rear = pose[:,:2] - .16*np.column_stack((np.cos(yaw),np.sin(yaw)))
    if case == 'bend':
        angle = np.arctan2(x, RADIUS_M-y)
        return first_crossing(RADIUS_M*(angle-angle[0]), 5.)
    if case in ('fork', 'fork-gap3', 'fork-gap3-approach'):
        survey = course_archive(cfg['course'], cfg['cone_layout'])
        scene = Scene(cfg['course'].rsplit('-',1)[1], 'mirrored' if cfg['mirror_course'] else 'authored', survey=survey)
        return first_crossing(scene.ref.stations(rear), 48.7)
    if case in ('transition', 'full-s-gap3'):
        ref = SReference(cfg['course'], cfg['cone_layout'])
        return first_crossing(np.array([ref.project(*xy)[0] for xy in rear]), 85.25)
    raise ValueError(case)


def scope_and_goal(record, cfg, rows, v):
    """Native placement scorers supply clearance; find the first finish separately for controller statistics."""
    case = record['case']
    trace = scene = None
    if case in ('east','west'):
        inp = dict(layout='marked', end=case, lookahead_m=1., run=record['run'], adaptive=cfg['adaptive'])
        turn, trace, scene, _, _ = score_turn(inp)
        landed = bool(turn['whole_body_exited'] and turn['visit'].get('legal_return'))
        metric = dict(goal_reached=landed, progress_m=turn['traveled_to_exit_or_end_m'],
                      minimum_swept_row_margin_m=turn['row_clearance_m'],
                      minimum_swept_cone_flange_margin_m=turn['flange_clearance_m'],
                      course_detail={k:turn[k] for k in ('visit','outcome','angle_around_bulb_deg','whole_body_exited',
                                    'final_zero_command_s','furthest_stage','final_search_phase','sampled_row_intersection')})
        n = turn['target_section_frames']
        seconds = turn['time_to_exit_or_end_s'] if landed else None
    elif case == 'circuit-2mps':
        course = get_course(cfg['course'],cfg['cone_layout'])
        projection = SurveyProjection(course)
        stations = [projection.project(*r['truth_xy_yaw'][:2])[0] for r in rows]
        first = v['course_completion']['lap_crossing']
        second = None
        second_checks = {}
        if first:
            i = first['sequence']-1
            _, detail = course_progress(course,rows[i:],stations[i:],cfg['speed_m_per_s'])
            second = detail['lap_crossing']
            end = second['sequence'] if second else len(rows)
            second_checks, _ = course_progress(course,rows[i:end],stations[i:end],cfg['speed_m_per_s'])
        n = second['sequence'] if second else len(rows)
        seconds = second['simulation_time_s'] if second else None
        replay = dict(checks=dict(v['checks']), course_completion={'lap_crossing':second}, trailing_stop_frames=0)
        score_speed_trial(replay, rows[:n], len(rows), cfg['fps'], course, projection, cfg['speed_m_per_s'], cfg['adaptive'])
        trial = replay['speed_trial']
        metric = dict(goal_reached=bool(second),progress_m=trial['rear_axle_travel_m'],
            minimum_swept_row_margin_m=trial['certified_lane_margin_m'],
            minimum_swept_cone_flange_margin_m=trial['certified_cone_clearance_m'],
            course_detail=dict(lap_length_m=course.length_m,first_lap=first,second_lap=second,second_lap_checks=second_checks,
                    peak_speed_m_per_s=trial['peak_speed_m_per_s'],first_departure=trial['first_departure'],
                    first_flange_contact=trial['first_cone_contact'],first_lane_departure=trial['first_boundary_exit'],
                    peak_applied_lateral_accel_m_per_s2=trial['peak_lateral_accel_m_per_s2'],
                    lane_boundary='Certified continuous margin to the surveyed nominal lane for the standard circuit.'))
    elif case in ('s-gap3-approach','s-gap3-extended'):
        survey = course_archive(cfg['course'],cfg['cone_layout'])
        gap = survey['placements']['gap3']['placement']['expanded_gap']
        target = gap['to_station_m']+2.
        ref = SReference(cfg['course'],cfg['cone_layout'])
        pose = np.array([r['truth_xy_yaw'] for r in rows])
        rear = pose[:,:2]-.16*np.column_stack((np.cos(pose[:,2]),np.sin(pose[:,2])))
        stations = np.array([ref.project(*xy)[0] for xy in rear])
        finish = first_crossing(stations,target)
        n = finish+1 if finish is not None else len(rows)
        seconds = rows[finish]['simulation_time_s'] if finish is not None else None
        metric = dict(goal_reached=finish is not None,progress_m=float(max(stations)-stations[0]),
            minimum_swept_row_margin_m=v['minimum_swept_row_margin_m'],
            minimum_swept_cone_flange_margin_m=v['minimum_swept_body_to_cone_flange_m'],
            course_detail=dict(target_station_m=target,furthest_station_m=float(max(stations)),
                               sampled_row_intersection=v['sampled_row_intersection']))
    elif case == 'round-trip':
        survey = course_archive(cfg['course'],cfg['cone_layout'])
        placement = survey['placements']['j08']
        trip = ShuttleProgress(survey['geometry'])
        poses, headings, bounds = motion_samples(rows,cfg['fps'],cfg['plant'])
        finish = None
        for i,pose in enumerate(poses):
            trip.update(*pose)
            if trip.round_trip:
                finish=i
                break
        if bool(finish is not None) != v['completed_round_trip']:
            raise ValueError('Independent full-shuttle crossing disagrees with archived score')
        stop = finish if finish is not None else len(poses)-1
        substeps = (len(poses)-1)//(len(rows)-1)
        n = stop//substeps+1
        seconds = finish/(substeps*cfg['fps']) if finish is not None else None
        walls = ShuttleClearance(placement['cones'],survey['geometry'],wall_records=placement.get('wall_cones'))
        gap = fixture_clearances(poses[:stop+1],headings[:stop+1],bounds[:stop],walls,walls.cones)
        metric = dict(goal_reached=trip.round_trip,
            progress_m=float(np.linalg.norm(np.diff(poses[:stop+1,:2],axis=0),axis=1).sum()),
            minimum_swept_row_margin_m=gap['minimum_swept_row_margin_m'],
            minimum_swept_cone_flange_margin_m=gap['minimum_swept_body_to_cone_flange_m'],
            course_detail=dict(**trip.summary(), sampled_row_intersection=gap['sampled_row_intersection'],
                full_window_row_margin_m=v['minimum_swept_row_margin_m'],
                full_window_flange_margin_m=v['minimum_swept_body_to_cone_flange_m'],
                full_window_sampled_row_intersection=v['sampled_row_intersection']))
    else:
        kind = {'fork-gap3':'fork','fork-gap3-approach':'fork','full-s-gap3':'transition'}.get(case,case)
        metric, _ = route_score(kind,record,rows,cfg,v)
        if case.startswith('single-row-'):
            crossed = v['course_completion']['open_finish_crossing']
            finish = crossed['sequence']-1 if crossed else None
            seconds = crossed['elapsed_s'] if crossed else None
        else:
            finish = ordinary_goal_capture(case, cfg, rows)
            seconds = rows[finish]['simulation_time_s'] if finish is not None else None
        if metric['goal_reached'] and finish is None:
            raise ValueError(f'Official scorer reached {case} finish but exposure grid did not')
        n = finish+1 if finish is not None else len(rows)
    if case in ('fork-gap3','fork-gap3-approach','full-s-gap3','s-gap3-approach','s-gap3-extended'):
        kind=cfg['course'].rsplit('-',1)[1]
        gap=course_archive(cfg['course'],cfg['cone_layout'])['placements'][kind]['placement']['expanded_gap']
        maximum=v['furthest_station_m'] if case in ('full-s-gap3','s-gap3-approach','s-gap3-extended') else v['max_station_m']
        metric['course_detail']['designated_gap']=dict(row=gap['row'],from_station_m=gap['from_station_m'],
            to_station_m=gap['to_station_m'],length_m=gap['gap_m'],start_station_m=cfg['start_station_m'],
            encountered_from_upstream=cfg['start_station_m']<=gap['from_station_m']<=maximum,
            exited_from_upstream=cfg['start_station_m']<=gap['from_station_m']<=gap['to_station_m']<=maximum)
    margin = min(metric['minimum_swept_row_margin_m'],metric['minimum_swept_cone_flange_margin_m'])
    metric.update(positive_swept_clearance=margin>0., clear_completion=bool(metric['goal_reached'] and margin>0.),
                  goal_time_s=seconds, control_exposures=n)
    return metric, n, trace, scene


def percentiles(values):
    if not len(values):
        return None
    return dict(zip(('min','median','p95','max'), map(float, np.percentile(values, [0,50,95,100]))))


def control_metrics(rows):
    policy = [r['policy'] for r in rows]
    v = np.array([r['command']['speed_m_per_s'] for r in rows])
    moving = v>0.
    physical = np.array([r['plant']['speed_m_per_s'] for r in rows])
    steer = np.degrees([r['command']['steering_rad'] for r in rows])
    nominal = np.array([p['preferred_lookahead_m'] for p,d in zip(policy,moving) if d])
    actual = np.array([p['lookahead_m'] for p,d in zip(policy,moving) if d])
    short = actual < nominal - 1e-6
    if np.any(actual>nominal+1e-6):
        raise ValueError('Target outside requested circle')
    first = next((i for i,x in enumerate(moving) if x),len(rows))
    halts = []
    for i in range(first, len(rows)):
        if moving[i]:
            continue
        if not halts or moving[i-1]:
            halts.append(dict(first_sequence=rows[i]['sequence'], reason=policy[i]['reason'], captures=0,
                              fresh_input=rows[i]['input_fresh'], motion_source=rows[i]['motion_used']['source'],
                              motion_valid=rows[i]['motion_used']['valid'], observed_cones=policy[i]['accepted_observation_count'],
                              candidate_gate_count=policy[i]['candidate_gate_count'], best_path_update_count=policy[i]['best_path_update_count']))
        halts[-1]['captures'] += 1
    distance = sum(math.dist(a['truth_xy_yaw'][:2],b['truth_xy_yaw'][:2]) for a,b in zip(rows,rows[1:]))
    raw_steps = np.diff(steer)
    consecutive = moving[1:] & moving[:-1]
    steps = abs(raw_steps[consecutive])
    # A resolved, one-frame direction reversal needs a >=1 degree input on both sides of the extremum.
    reverse = (consecutive[:-1] & consecutive[1:] & (raw_steps[:-1]*raw_steps[1:]<0.)
               & (abs(raw_steps[:-1])>=1.) & (abs(raw_steps[1:])>=1.))
    supported = [p for p,d in zip(policy,moving) if d]
    obsolete_lateral = [p for p in supported if p['path_mode']=='single_boundary' and abs(p['target'][1]) > .54*p['lookahead_m']]
    adaptive_binding = Counter()
    for p in supported:
        if not p['adaptive'] or p['speed_m_per_s'] >= min(p['lookahead_speed_limit_m_per_s'],p['target_speed_limit_m_per_s'])-1e-6:
            continue
        for field in ('curve_speed_limit_m_per_s','horizon_speed_limit_m_per_s','accel_speed_limit_m_per_s'):
            if math.isclose(p[field],p['speed_m_per_s'],abs_tol=1e-8):
                adaptive_binding[field]+=1
    source = Counter(r['motion_used']['source'] for r in rows)
    policy_ms=[(r['timing']['policy_end_ns']-r['timing']['policy_start_ns'])/1e6 for r in rows]
    return dict(drive_frames=int(moving.sum()), short_target_frames=int(short.sum()),
        short_target_by_path_mode=dict(Counter(p['path_mode'] for p,s in zip(supported,short) if s)),
        above_previous_one_row_lateral_fraction_frames=len(obsolete_lateral),
        preferred_m=percentiles(nominal), actual_m=percentiles(actual), short_target_m=percentiles(actual[short]),
        commanded_speed_driving_m_per_s=percentiles(v[moving]), commanded_speed_on_short_targets_m_per_s=percentiles(v[moving][short]),
        shared_radius_cap_binding_frames=int(sum(s and math.isclose(p['lookahead_speed_limit_m_per_s'],p['speed_m_per_s'],abs_tol=1e-8)
            for p,s in zip(supported,short))),
        adaptive_bound_at_speeds_below_shared_caps=dict(adaptive_binding),
        shared_target_curvature_cap_binding_frames=sum(p['target_speed_limit_m_per_s']<p['cruise_speed_m_per_s']-1e-6 and
            math.isclose(p['target_speed_limit_m_per_s'],p['speed_m_per_s'],abs_tol=1e-8) for p in supported),
        policy_compute_ms=percentiles(policy_ms), course_distance_travelled_m=distance, mean_applied_speed_m_per_s=float(np.mean(physical)),
        positive_commands_by_path_mode=dict(Counter(p['path_mode'] for p,d in zip(policy,moving) if d)),
        stopped_after_driving=halts, stop_frames_after_driving=sum(h['captures'] for h in halts),
        invalid_motion_after_initial=sum(not r['motion_used']['valid'] for r in rows[1:]), motion_sources=dict(source),
        steering_step_driving_deg=percentiles(steps), steering_changes_ge_1deg_reversing_next_frame=int(reverse.sum()),
        steering_step_sum_deg_per_m=(float(steps.sum()/distance) if distance else None),
        peak_abs_applied_lateral_acceleration_m_per_s2=max(abs(r['plant']['lateral_accel_m_per_s2']) for r in rows))


def analyze(record):
    folder = ROOT/record['run']
    cfg_doc = read(folder/'setup.json')
    cfg = cfg_doc['settings']
    v = read(folder/'verification.json')
    profile = tomllib.loads(current_profile_bytes(recorded_parameter_file(folder,cfg_doc).read_bytes()).decode())
    case = record['case']
    if (arguments(case,record['mode'])!=record['arguments'] or cfg['adaptive']!=(record['mode']=='adaptive')
        or (cfg['speed_m_per_s'],cfg['fps'],cfg['pan_rule'],cfg['camera_model'],cfg['plant'],cfg['odometry'],cfg['vio_motion'])
           != (2. if case=='circuit-2mps' else 1.,30,'pursuit-preview','d455','limited','vio','screened') or profile['pan']['pursuit_preview_radius_m']!=1.
        or profile['pursuit']['lookahead_m']!=1. or record['course']!=cfg['course']):
        raise ValueError(f'{folder}: run conflicts with study settings')
    scene = course_scene(cfg['course'],cfg['cone_layout'])
    scene_hash = hashlib.sha256(scene.read_bytes()).hexdigest()
    if cfg_doc['source_sha256'][str(scene.relative_to(ROOT))]!=scene_hash:
        raise ValueError(f'{folder}: archived and scored scenes differ')
    rows=lines(folder/'frames.jsonl')
    if len(rows)!=cfg['frames'] or not all(r['sequence']==i for i,r in enumerate(rows,1)):
        raise ValueError(f'{folder}: incomplete recording')
    metric,n,trace,layout = scope_and_goal(record,cfg,rows,v)
    metric.update(case=case,cruise_m_per_s=cfg['speed_m_per_s'],mode=record['mode'],repeat=record['repeat'],course=cfg['course'],run=record['run'],
        total_frames=len(rows), fresh_frames=sum(r['input_fresh'] for r in rows),
        invalid_motion_after_initial_full_recording=sum(not r['motion_used']['valid'] for r in rows[1:]),
        plant_steer_verification=all(v['checks'][k] for k in v['checks'] if k in
            ('odometry_inputs','command_timing','motion_from_commands','actuator_replay','steering_from_cones','independent_steering','boundary_history')),
        native_failed_checks=[k for k,b in v['checks'].items() if not b], scene_sha256=scene_hash,
        profile_sha256=cfg_doc['policy_parameters_sha256'], policy_sha256=cfg_doc['policy_sha256'],
        controls=control_metrics(rows[:n]))
    if case.startswith('single-row-'):
        side, = {c.side for c in get_course(case).cones}
        metric['true_side']=side
        metric['false_bilateral_drive_frames']=metric['controls']['positive_commands_by_path_mode'].get('bilateral_delaunay',0)
        metric['wrong_single_side_drive_frames']=sum(r['command']['speed_m_per_s']>0 and r['policy']['path_mode']=='single_boundary' and
            r['policy']['boundary_side']!=side for r in rows[:n])
    measured_intersection = metric['course_detail'].get('sampled_row_intersection', v.get('sampled_row_intersection'))
    metric['sampled_row_intersection'] = False if metric['minimum_swept_row_margin_m']>0. else measured_intersection
    if case=='s-gap3-approach':
        metric['study_role']='short_gap_pilot'
    elif record['repeat']>1:
        metric['study_role']='independent_repeat'
    elif cfg['speed_m_per_s']==2.:
        metric['study_role']='higher_speed_circuit'
    else:
        metric['study_role']='primary_1mps'
    strict = all(k=='completed_round_trip' and case in ('east','west') for k in metric['native_failed_checks'])
    if case in ('s-gap3-approach','s-gap3-extended'):
        # The full-S oracle requires starting upstream of its one-row section and reaching 85.25 m.
        # This case starts between those features and scores passage through the measured gap.
        strict = all(v['checks'][key] for key in ('complete','fresh_exact_detections','valid_motion','odometry_inputs',
            'command_timing','motion_from_commands','steering_from_cones','boundary_history',
            'positive_swept_row_margin','positive_swept_flange_margin'))
    if case=='circuit-2mps':
        interval=1/cfg['fps']
        invalid=[r['sequence'] for i,r in enumerate(rows[:n]) if not validate_decision(
            r,cfg['speed_m_per_s'],cfg['adaptive'],interval,cfg['odometry'],
            rows[i-1]['command']['speed_m_per_s'] if i else 0.,policy_sha256=cfg_doc['policy_sha256'])]
        metric['course_detail']['invalid_decision_sequences_through_goal']=invalid
        metric['course_detail']['boundary_history_through_goal']=validate_boundary_history(rows[:n],cfg['odometry'])
        strict=(strict and not invalid and metric['course_detail']['boundary_history_through_goal']
                and all(metric['course_detail']['second_lap_checks'].values()))
    metric['strict_pass']=bool(strict and metric['clear_completion'] and not metric.get('false_bilateral_drive_frames')
                                and not metric.get('wrong_single_side_drive_frames'))
    norm, *other = matched_conditions(cfg_doc,profile)
    norm.pop('adaptive')
    pair_controls = [norm,*other,cfg['frames'],cfg['start_station_m'],cfg['cone_layout'],cfg_doc['spawn_base_xy_yaw'],scene_hash]
    return metric,pair_controls,(trace,layout)


def plots(runs, traces, previous, dest):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D
    pair = [r for r in runs if r['repeat']==1 and r['cruise_m_per_s']==1. and r['case']!='s-gap3-approach']
    cases = [k for k in CASES if any(r['case']==k for r in pair)]
    fig,(ax,bx)=plt.subplots(1,2,figsize=(11.4,1.75+.41*len(cases)),sharey=True)
    fig.subplots_adjust(left=.20,right=.98,top=.81,bottom=.15,wspace=.12)
    colors={'fixed':'#28777b','adaptive':'#b54e2a'}
    for r in pair:
        y=cases.index(r['case']) + (-.13 if r['mode']=='fixed' else .13)
        marker = 'o' if r['goal_reached'] else 'X'
        ax.scatter(100*min(r['minimum_swept_row_margin_m'],r['minimum_swept_cone_flange_margin_m']), y,
                   c=colors[r['mode']],marker=marker,s=50,zorder=3)
        if r['controls']['drive_frames']:
            bx.scatter(100*r['controls']['short_target_frames']/r['controls']['drive_frames'],y,c=colors[r['mode']],marker=marker,s=50,zorder=3)
    for a in (ax,bx):
        a.grid(axis='x',color='#d3dbdd',alpha=.75)
        a.set_axisbelow(True)
        a.spines[['top','right','left']].set_visible(False)
        a.tick_params(axis='y',length=0)
    ax.axvline(0,ls=':',color='#6f3c3c')
    ax.set_yticks(range(len(cases)),[NAMES[k] for k in cases])
    ax.invert_yaxis()
    ax.set_xlabel('Minimum swept clearance (cm)')
    bx.set_xlabel('Driving captures using a shorter target (%)')
    fig.suptitle('Fixed and adaptive pursuit on the same tracks',fontsize=16,weight='bold',y=.99)
    handles=[Line2D([],[],marker='o',lw=0,color=colors[k],label=k.capitalize()) for k in MODES]+[Line2D([],[],marker='X',lw=0,color='#5a666e',label='Goal missed')]
    fig.legend(handles=handles,ncol=3,loc='upper center',bbox_to_anchor=(.55,.935),frameon=False)
    fig.savefig(dest/'comparison.png',dpi=155)
    plt.close(fig)
    ends=[e for e in ('east','west') if any((e,m,1) in traces for m in MODES)]
    if not ends:
        return
    fig, axes=plt.subplots(len(ends),2,figsize=(11.6,2.95*len(ends)+.9),squeeze=False,gridspec_kw={'width_ratios':[1.4,1.]})
    fig.subplots_adjust(left=.07,right=.97,top=.845,bottom=.10,hspace=.42,wspace=.27)
    for j,end in enumerate(ends):
        ax,bx=axes[j]
        ax.set_ylabel('Left of approach (m)')
        bx.set_ylabel('Applied speed (m/s)')
        bx.set_ylim(-.06,1.1)
        bx.grid(alpha=.25)
        archived = next((r for r in previous if r['case']==end), None)
        if archived:
            old_rows=lines(ROOT/archived['run']/'frames.jsonl')
            pose=np.array([r['truth_xy_yaw'] for r in old_rows])
            rear=pose[:,:2]-.16*np.column_stack((np.cos(pose[:,2]),np.sin(pose[:,2])))
            marks=course_archive('double-turnaround-j08','smooth-outer')['geometry']['landmarks']
            mouth=np.array(marks[end+'_mouth'])
            axis=marks[end+'_center']-mouth
            axis/=np.linalg.norm(axis)
            before=(rear-mouth)@np.column_stack((axis,[-axis[1],axis[0]]))
        for mode in MODES:
            record=next((r for r in pair if r['case']==end and r['mode']==mode),None)
            if not record:
                continue
            trace,scene=traces[end,mode,1]
            walls, markers, center=scene
            if not ax.lines:
                for line in walls:
                    ax.plot(line[:,0],line[:,1],color='#c9d0d3',lw=1)
                ax.scatter(*markers.T,c='#3b5968',s=10,marker='^')
                ax.axvline(center,ls=':',lw=1,color='#7f929b')
                if archived:
                    ax.plot(*before.T,c='#6460a5',lw=2.2,ls=':')
                    ax.scatter(*before[-1],s=58,marker='X',c='#6460a5',zorder=6)
            ax.plot(*trace.T,c=colors[mode],lw=2.2 if mode=='fixed' else 1.7,ls='-' if mode=='fixed' else '--')
            if not record['goal_reached']:
                ax.scatter(*trace[-1],s=55,marker='X',c=colors[mode],zorder=6)
            rows=lines(ROOT/record['run']/'frames.jsonl')[:record['control_exposures']]
            t=np.array([r['simulation_time_s'] for r in rows])
            speed=np.array([r['plant']['speed_m_per_s'] for r in rows])
            bx.plot(t,speed,c=colors[mode],lw=1.8,ls='-' if mode=='fixed' else '--')
            short=np.array([r['command']['speed_m_per_s']>0 and r['policy']['lookahead_m']<r['policy']['preferred_lookahead_m']-1e-6 for r in rows])
            bx.scatter(t[short],speed[short],s=6,color=colors[mode],alpha=.65)
        ax.set(xlim=(-.3,center+1.8), ylim=(-1.95,1.95), aspect='equal', adjustable='box')
        ax.set_title(NAMES[end],loc='left',weight='bold')
        ax.set_xlabel('Distance along approach axis from mouth (m)')
        bx.set_xlabel('Time since spawn (s)')
    fig.suptitle('Rear-axle route and applied speed through the marked U-turns',fontsize=16,weight='bold',y=.99)
    legend=[Line2D([],[],color=colors[m],ls='-' if m=='fixed' else '--',label=m.capitalize()) for m in MODES]
    if any(r['case'] in ends for r in previous):
        legend.append(Line2D([],[],color='#6460a5',ls=':',marker='X',label='Previous fixed (stopped)'))
    fig.legend(ncol=3,handles=legend,loc='upper center',bbox_to_anchor=(.52,.946),frameon=False)
    fig.text(.5,.012,'Speed dots mark captures with a supported endpoint inside the preferred wheel-target circle. First launch of each pair.',ha='center',fontsize=9)
    fig.savefig(dest/'turns.png',dpi=155)
    plt.close(fig)



def plot_circuit(runs, dest):
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D

    pair = [r for r in runs if r['case']=='circuit-2mps' and r['repeat']==1]
    if not pair:
        return
    fig, (route, speed) = plt.subplots(1, 2, figsize=(10.6, 4.), gridspec_kw={'width_ratios':[1.03, 1.]})
    fig.subplots_adjust(left=.075, right=.97, bottom=.16, top=.77, wspace=.27)
    course = get_course('circuit','missing')
    route.scatter([c.x for c in course.cones], [c.y for c in course.cones], marker='^', s=13, color='#34566e')
    for r in sorted(pair, key=lambda r: MODES.index(r['mode'])):
        mode = r['mode']
        color = '#28777b' if mode=='fixed' else '#b54e2a'
        style = '-' if mode=='fixed' else '--'
        scope = lines(ROOT/r['run']/'frames.jsonl')[:r['control_exposures']]
        pose = np.array([row['truth_xy_yaw'] for row in scope])
        rear = pose[:,:2]-.16*np.column_stack((np.cos(pose[:,2]), np.sin(pose[:,2])))
        route.plot(*rear.T, color=color, ls=style, lw=1.65)
        if not r['goal_reached']:
            route.scatter(*rear[-1], marker='X', s=58, color=color, zorder=4)
        t = np.array([row['simulation_time_s'] for row in scope])
        meters_per_second = np.array([row['plant']['speed_m_per_s'] for row in scope])
        speed.plot(t,meters_per_second,color=color,ls=style,lw=1.5,label=mode.capitalize())
        for crossing in [r['course_detail']['first_lap'], r['course_detail']['second_lap']]:
            if crossing:
                when = crossing['simulation_time_s']
                speed.scatter(when,np.interp(when,t,meters_per_second),facecolors='white',edgecolors=color,s=38,zorder=4)
    route.set(xlabel='World x (m)', ylabel='World y (m)', aspect='equal', adjustable='box')
    speed.set(xlabel='Time since spawn (s)', ylabel='Applied speed (m/s)', ylim=(-.07,2.13))
    speed.grid(alpha=.23)
    handles,labels=speed.get_legend_handles_labels()
    handles += [Line2D([],[],marker='o',mfc='white',mec='#45525a',lw=0)]
    labels += ['Completed lap']
    fig.legend(handles,labels,ncol=3,loc='upper center',bbox_to_anchor=(.53,.915),frameon=False)
    fig.suptitle('Two-lap circuit with a 2 m/s cruise ceiling',fontsize=16,weight='bold',y=.985)
    fig.savefig(dest/'circuit.png',dpi=155)
    plt.close(fig)


def summarize(runs):
    result = {}
    for role in sorted({r['study_role'] for r in runs}):
        result[role] = {}
        for mode in MODES:
            group = [r for r in runs if r['study_role']==role and r['mode']==mode]
            if not group:
                continue
            result[role][mode] = dict(drives=len(group), route_goals_reached=sum(r['goal_reached'] for r in group),
                clear_finishes=sum(r['clear_completion'] for r in group), strict_passes=sum(r['strict_pass'] for r in group),
                positive_swept_clearance_drives=sum(r['positive_swept_clearance'] for r in group),
                confirmed_sampled_row_intersection_drives=sum(r['sampled_row_intersection'] is True for r in group),
                positive_swept_flange_clearance_drives=sum(r['minimum_swept_cone_flange_margin_m']>0. for r in group),
                invalid_motion_after_initial_through_goal_drives=sum(r['controls']['invalid_motion_after_initial']>0 for r in group),
                stopped_commands_after_motion_through_goal_drives=sum(bool(r['controls']['stopped_after_driving']) for r in group),
                shortened_target_drives=sum(r['controls']['short_target_frames']>0 for r in group),
                shortened_target_frames=sum(r['controls']['short_target_frames'] for r in group),
                driving_frames_through_goal=sum(r['controls']['drive_frames'] for r in group),
                fresh_captures=sum(r['fresh_frames'] for r in group), recorded_captures=sum(r['total_frames'] for r in group))
    return result

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('input',type=Path,default=ROOT/'.local/preferred-lookahead',nargs='?')
    p.add_argument('--output',type=Path,default=DEST)
    opts=p.parse_args()
    dest=opts.output
    dest.mkdir(parents=True,exist_ok=True)
    records=[read(path) for path in sorted(opts.input.glob('*.json'))]
    controls={}
    runs=[]
    traces={}
    if not records:
        p.error('No launch manifests')
    for record in records:
        m,condition,trace=analyze(record)
        k=m['case']
        identity=(k,m['mode'],m['repeat'])
        if identity in traces or k in controls and condition!=controls[k]:
            raise ValueError(f'Unmatched or duplicated {identity}')
        controls[k]=condition
        traces[identity]=trace
        runs.append(m)
        print(k,m['mode'],m['repeat'],'goal',m['goal_reached'],'strict',m['strict_pass'],'short',m['controls']['short_target_frames'],flush=True)
    old=read(ROOT/'docs/camera-preview-study/results.json')['runs']
    prior=[]
    for o in old:
        if o['camera_radius_m']!=1. or o['case'] not in controls:
            continue
        match=next(r for r in runs if r['case']==o['case'])
        new=read(ROOT/match['run']/'setup.json')
        previous_setup=ROOT/o['run']/'setup.json'
        if not previous_setup.exists():
            continue
        prev=read(previous_setup)
        old_cfg=prev['settings']
        current_cfg=new['settings']
        if (any(v!=current_cfg[k] for k,v in old_cfg.items() if k not in ('adaptive','timeout'))
            or new['spawn_base_xy_yaw']!=prev['spawn_base_xy_yaw'] or match['scene_sha256']!=o['scene_sha256']
            or new['effective_imu_profile_sha256']!=prev['effective_imu_profile_sha256'] or new['isaac_version']!=prev['isaac_version']):
            raise ValueError(f'Historical reference has different physical conditions for {o["case"]}')
        prior.append({k:o[k] for k in ('case','course','run','clear_completion','study_pass','goal_reached','minimum_swept_row_margin_m','minimum_swept_cone_flange_margin_m','course_detail')})
    data=dict(protocol={'modes':MODES,'camera_preview_radius_m':1.,'primary_cruise_m_per_s':1.,'circuit_sensitivity_cruise_m_per_s':2.,'fps':30,'fixed_preference_m':1.,
            'statistics_window':'From spawn through first goal crossing or final capture; zero commands after first motion count as stops. Swept clearances follow the native course-specific scoring windows.',
            'steering_step':'Absolute commanded steering difference on consecutive positive-command exposures. Reversal count requires two opposite changes each at least one degree.'},
            historical_fixed=prior,summary=summarize(runs),runs=runs)
    (dest/'results.json').write_text(json.dumps(data,indent=2,allow_nan=False)+'\n')
    plots(runs,traces,prior,dest)
    plot_circuit(runs,dest)

if __name__=='__main__':
    main()
