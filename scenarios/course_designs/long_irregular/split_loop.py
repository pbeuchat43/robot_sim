"""Evaluate the split course in closed loop with ideal unlabeled cones and the limited plant.

The policy receives a relative base pose increment and a range-sorted forward fan.
Survey row labels, the divider polyline, stations and branch names are used only
by the independent evaluator. The archived baseline is the policy before split work.
"""
import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
import gzip
import hashlib
from itertools import product
import json
import math
from pathlib import Path
import sys
from types import ModuleType

import numpy as np
from split_score import (Scene, Decisions, summary, relative_branch, oriented_body_segment,
                         state_change, WIDTH_RANGE)

import closed_loop as drive

HERE = Path(__file__).resolve().parent
BASELINE = HERE/'policy-before-split.py.gz'
STARTS = {'upstream':2.5, 'fork_near':20.}
OFFSETS = (-.15,0.,.15)
LEVELS = ('clean','regular','stress')
FINISH = 48.7


def source_bytes(path):
    return gzip.decompress(path.read_bytes()) if path.suffix=='.gz' else path.read_bytes()


@lru_cache(maxsize=2)
def load_policy(path):
    path=drive.policy_source(path)
    if path.suffix!='.gz':
        return drive.policy_class(str(path))
    mod=ModuleType('cone_policy.archived_split_policy')
    mod.__package__='cone_policy'
    mod.__file__=str(path)
    sys.modules[mod.__name__]=mod
    exec(compile(source_bytes(path),str(path),'exec'),mod.__dict__)
    return mod.Policy


def trial(job):
    level,orientation,start,offset,mode,source=job
    scene=Scene(level,orientation)
    station=STARTS[start]
    base=scene.spawn(station,offset)
    initial_pose=[base.x,base.y,base.yaw]
    previous,actuators=base,drive.Actuators()
    policy=load_policy(source)(speed_m_s=drive.SPEED,adaptive=False,offset_mode=mode)
    decisions=Decisions()
    stop_age=travel=0.
    flange=divider_margin=outer_margin=math.inf
    min_divided_flange=math.inf
    first_hazard=None
    outcome='time_limit'
    limit=math.ceil(((FINISH-station)/drive.SPEED*2+15)/drive.DT)
    for frame in range(limit):
        observed=drive.observations(scene.cones,base)
        decision=policy.step(drive.ego_delta(previous,base),observed,drive.DT)
        decisions.observe(scene,decision,base,station,frame)
        old_speed=actuators.speed_m_s
        previous=base
        base,actuators,poses,bounds=drive.advance(base,actuators,decision['speed_m_s'],decision['steering_rad'])
        centers,dirs,dist,bounds=drive.clearance_samples(poses,bounds,scene.cones)
        rear=centers-drive.MID*dirs
        stations,signed,line=scene.branch_samples(centers,dirs)
        hazards=[]
        contact=np.flatnonzero(dist<=0.)
        if len(contact):
            hazards.append((int(contact[0]),'cone_contact'))
        near_div=np.isfinite(line).any()
        if near_div:
            cuts=np.flatnonzero(np.abs(line)<1e-10)
            if len(cuts):
                hazards.append((int(cuts[0]),'divider_crossing'))
        outer=[]
        for label,side in (('left outer',scene.hand),('right outer',-scene.hand)):
            _,margin=oriented_body_segment(centers,dirs,scene.rows[label],side)
            outer.append(margin)
            hit=np.flatnonzero(margin<=0.)
            if len(hit):
                hazards.append((int(hit[0]),'outer_boundary_crossing'))
        end=len(stations)
        if hazards:
            which,outcome=min(hazards)
            end=which+1
            first_hazard={'at_station_m':float(stations[which]),'at_initial_pose':frame==0 and which==0,
                          'events_at_first_sample':[kind for i,kind in hazards if i==which]}
        station=float(stations[end-1])
        travel+=float(np.linalg.norm(np.diff(rear[:end],axis=0),axis=1).sum())
        flange=min(flange,drive.swept_minimum(dist[:end],bounds[:end-1]))
        outer_margin=min(outer_margin,drive.swept_minimum(np.minimum(outer[0][:end],outer[1][:end]),bounds[:end-1]))
        if near_div:
            active=np.isfinite(line[:end])
            intervals=active[:-1]&active[1:]
            if intervals.any():
                separation=np.abs(line[:end])
                divider_margin=min(divider_margin,float((np.minimum(separation[:-1],separation[1:])-bounds[:end-1])[intervals].min()))
                min_divided_flange=min(min_divided_flange,float((np.minimum(dist[:end-1],dist[1:end])-bounds[:end-1])[intervals].min()))
            for j in np.flatnonzero((stations[:end]>=22.5)&(stations[:end]<=35.5)&(np.abs(line[:end])>1e-8)):
                physical='upper' if scene.hand*signed[j]>0 else 'lower'
                state_change(decisions.occupancy,physical,stations[j])
        if hazards:
            break
        if station>=FINISH:
            outcome='completed'
            break
        stop_age=stop_age+drive.DT if decision['state']=='stopped' and max(old_speed,actuators.speed_m_s)<.001 else 0.
        if stop_age>=3.-1e-9:
            outcome='stopped'
            break
    branch=decisions.occupancy[0]['value'] if decisions.occupancy else None
    wrong_planned=bool(branch and any(s['value']!=branch for s in decisions.plans))
    measured=summary(decisions.measured)
    remembered=summary(decisions.remembered)
    errors=decisions.width_errors
    width_error=(dict(samples=len(errors),median_signed_m=float(np.median(errors)),
                      p95_absolute_m=float(np.percentile(np.abs(errors),95))) if errors else None)
    recovery=decisions.wide_recovery_stations
    truth_backed=bool(decisions.plans and measured and abs(measured['median_m']-1.)<=.20 and
                      not decisions.width_above_midpoint and not decisions.bad and not wrong_planned)
    passed=bool(outcome=='completed' and flange>0 and outer_margin>0 and divider_margin>0
                and len(decisions.occupancy)==1 and decisions.verified_merge and truth_backed)
    finite=lambda n:float(n) if math.isfinite(n) else None
    return dict(placement=level,orientation=orientation,start=start,start_station_m=STARTS[start],
                driver_lateral_offset_m=offset,offset_mode=mode,outcome=outcome,passed=passed,
                start_body_xy_yaw=initial_pose,
                end_station_m=station,rear_axle_travel_m=travel,frames=frame+1,first_hazard=first_hazard,
                first_drive_frame=decisions.initial_first_drive,first_stop_after_motion=decisions.stop_after,
                last_reason=decision['reason'],mode_counts=dict(decisions.modes),
                branch_authored=branch,branch_driver_relative=relative_branch(branch,scene.hand),
                occupancy_changes=decisions.occupancy,near_planned_branch_changes=decisions.plans,
                near_plan_disagreed_with_occupied_branch=wrong_planned,
                supported_outer_merge=decisions.verified_merge,flange_clearance_lower_m=flange,
                outside_boundary_clearance_lower_m=outer_margin,divider_line_clearance_lower_m=finite(divider_margin),
                divided_flange_clearance_lower_m=finite(min_divided_flange),
                peak_fork_command_step_deg=decisions.fork_jump,peak_merge_command_step_deg=decisions.merge_jump,
                divided_zone_gate_types=dict(decisions.gate_types),gate_or_path_violations=dict(decisions.bad),
                first_violation_station_m=decisions.first_bad,midsection_measured_width=measured,midsection_remembered_width=remembered,
                midsection_actual_passage_width=summary(decisions.actual_width),
                midsection_measured_minus_physical_width=width_error,
                midsection_frames_width_at_least_1_5m=decisions.width_above_midpoint,
                midsection_mode_counts=dict(decisions.width_modes),wide_gate_recovery_frames=len(recovery),
                first_wide_gate_recovery_station_m=recovery[0] if recovery else None,
                last_wide_gate_recovery_station_m=recovery[-1] if recovery else None)


def grouped(rows):
    result=[]
    for level in LEVELS:
        for branch in ('left','right',None):
            cases=[r for r in rows if r['placement']==level and r['branch_driver_relative']==branch]
            if not cases:
                continue
            result.append(dict(placement=level,branch_driver_relative=branch,tests=len(cases),
                               passed=sum(c['passed'] for c in cases),outcomes=dict(Counter(c['outcome'] for c in cases)),
                               min_flange_clearance_m=min(c['flange_clearance_lower_m'] for c in cases),
                               max_fork_command_step_deg=max(c['peak_fork_command_step_deg'] for c in cases),
                               max_merge_command_step_deg=max(c['peak_merge_command_step_deg'] for c in cases)))
    return result


def matched_comparison(previous, current):
    def key(row):
        return tuple(row[k] for k in ('placement','orientation','start','driver_lateral_offset_m','offset_mode'))

    before={key(row):row for row in previous}
    result=[]
    for level in LEVELS:
        rows=[row for row in current if row['placement']==level]
        if not rows:
            continue
        pairs=[(before[key(row)],row) for row in rows]
        changed=[dict(orientation=b['orientation'],start=b['start'],offset_m=b['driver_lateral_offset_m'],
                      offset_mode=b['offset_mode'],before_outcome=a['outcome'],after_outcome=b['outcome'],
                      before_passed=a['passed'],after_passed=b['passed'])
                 for a,b in pairs if (a['outcome'],a['passed'])!=(b['outcome'],b['passed'])]
        both_pass=[(a,b) for a,b in pairs if a['passed'] and b['passed']]
        result.append(dict(placement=level,matched=len(pairs),before_passed=sum(a['passed'] for a,b in pairs),
                           after_passed=sum(b['passed'] for a,b in pairs),outcome_changes=changed,
                           branch_changed_among_paired_passes=sum(a['branch_driver_relative']!=b['branch_driver_relative']
                                                                  for a,b in both_pass),
                           paired_passes=len(both_pass)))
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--levels',nargs='+',choices=LEVELS,default=LEVELS)
    parser.add_argument('--orientations',nargs='+',choices=('authored','mirrored'),default=('authored','mirrored'))
    parser.add_argument('--starts',nargs='+',choices=STARTS,default=tuple(STARTS))
    parser.add_argument('--offsets',nargs='+',type=float,default=OFFSETS,help='metres left of the neutral rear-axle spine')
    parser.add_argument('--modes',nargs='+',choices=('fixed','remembered'),default=('fixed','remembered'))
    parser.add_argument('--policy-file',type=Path,default=drive.policy_source(),help='use policy-before-split.py.gz for baseline')
    parser.add_argument('--compare-with',type=Path,help='score JSON for the same trials with the previous policy')
    parser.add_argument('--jobs',type=int,default=1)
    parser.add_argument('--output',type=Path)
    args=parser.parse_args()
    if args.jobs<1 or any(not math.isfinite(x) for x in args.offsets):
        parser.error('jobs must be positive and offsets must be finite')
    source=drive.policy_source(args.policy_file)
    initial_hash=hashlib.sha256(source_bytes(source)).hexdigest()
    jobs=list(product(args.levels,args.orientations,args.starts,args.offsets,args.modes,[str(source)]))
    if args.jobs==1:
        rows=list(map(trial,jobs))
    else:
        with ProcessPoolExecutor(max_workers=args.jobs) as pool:
            rows=list(pool.map(trial,jobs))
    if hashlib.sha256(source_bytes(source)).hexdigest()!=initial_hash:
        raise RuntimeError('Policy changed while scoring. Repeat against one revision.')
    totals=grouped(rows)
    for t in totals:
        print(t['placement'],t['branch_driver_relative'],t['passed'],'/',t['tests'],t['outcomes'])
    if args.output:
        meta=dict(policy_sha256=initial_hash,runner_sha256=drive.digest(Path(__file__)),
                  scorer_sha256=drive.digest(HERE/'split_score.py'),common_runner_sha256=drive.digest(HERE/'closed_loop.py'),plant_sha256=drive.digest(drive.AUTONOMY/'plant.py'),
                  survey_sha256=drive.digest(HERE/'surveys.json.gz'),control_hz=1./drive.DT,speed_m_s=drive.SPEED,
                  adaptive_speed=False,plant='limited',cone_flange_radius_m=drive.FLANGE,
                  physical_body_m=[2.*drive.HALF_LENGTH,2.*drive.HALF_WIDTH],
                  gate_scoring='Unlabeled, range-ordered exact centers to policy. Offline matching of gate endpoints to surveyed cones at 0.1 mm tolerance.',
                  branches='Authored upper lies left of the original spine. Driver-relative left/right reverse in reflected geometry. No preferred branch is supplied.',
                  gate_window_m=[22.2,35.8],physical_commitment_window_m=[22.5,35.5],
                  width_scoring_window_m=WIDTH_RANGE,expected_passage_width_m=1.,
                  fork_merge_steering_windows_m=[[17.,25.],[34.,42.]],finish_station_m=FINISH,
                  full_survey_length_m=52.7,merge_confirmation_m='At least 2 m of contiguous independently matched two-outer-row decisions after station 41.5.',
                  threshold='Pass requires reaching finish, positive swept flange and boundary margins, one occupied passage with matching near gate evidence, no mixed/blocked selected gates or paths, grounded merge and median measured width within 0.20 m of 1 m with no retained outside-span width >=1.5 m in the core.',
                  sensing='Ideal motion increment; exact cone centers from x=0.25..4m and ±45 degrees in the body frame. No imagery, rendering, noise, detector or occlusion.')
        output=dict(method=meta,by_branch=totals,trials=rows)
        if args.compare_with:
            old=json.loads(args.compare_with.read_text())
            for k in ('runner_sha256','scorer_sha256','common_runner_sha256','plant_sha256','survey_sha256'):
                if meta[k]!=old['method'][k]:
                    raise ValueError(f'Cannot compare runs: {k} changed')
            output.update(baseline_policy_sha256=old['method']['policy_sha256'],
                          comparison=matched_comparison(old['trials'],rows))
        args.output.write_text(json.dumps(output,indent=2,allow_nan=False)+'\n')


if __name__=='__main__':
    main()
