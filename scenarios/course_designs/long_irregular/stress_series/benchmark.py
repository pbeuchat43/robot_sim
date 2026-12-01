# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Reproduce geometric checks and closed-loop stress sweeps on the fixed public survey."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from collections import Counter
import gzip
from itertools import product
import json
import math
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from unittest.mock import patch

import numpy as np
from scipy.spatial import cKDTree

import fixtures
import geometry_check as geom
from shuttle import RowClearance, ShuttleClearance, ShuttleProgress, gap_points, surveyed_walls
import closed_loop as drive
import split_loop
from split_score import Scene
from policy_parameters import PARAMS

HERE=Path(__file__).resolve().parent
OFFSETS=(-.15,0.,.15)
MODES=('fixed','remembered')
SHUTTLE_STARTS=[('trunk',direction,offset) for direction in ('east','west') for offset in OFFSETS]
SHUTTLE_STARTS += [('bulb',end,arm) for end in ('east','west') for arm in (-.5,.5)]
SHUTTLE_STARTS += [('gap',direction,0.) for direction in ('east','west')]


def shuttle_start(scene,variant,kind,end,offset):
    name='double-turnaround-'+variant
    if kind=='trunk':
        yaw=0. if end=='east' else math.pi
        return drive.Pose(*fixtures.shuttle_pose(name,None,offset if end=='east' else -offset,yaw))
    if kind=='gap':
        # The midpoint spawn is inside every tested gap. Start the two reciprocal probes
        # 7 m away, keeping the same pose when the physical gap widens.
        station=fixtures.shuttle_stations()[1][-1]-7. if end=='east' else 7.
        return drive.Pose(*fixtures.shuttle_pose(name,station,offset,0. if end=='east' else math.pi))
    marks=scene['landmarks']
    mouth=np.asarray(marks[end+'_mouth'])
    tangent=np.asarray(marks[end+'_center'])-mouth
    tangent/=np.linalg.norm(tangent)
    left=np.array([-tangent[1],tangent[0]])
    center=mouth+(3.5+drive.MID)*tangent+offset*left
    return drive.Pose(*center,math.atan2(tangent[1],tangent[0]))


def split_scene(variant,orientation,course):
    return Scene(variant,orientation,survey=course)


class GapAudit:
    """Measure the physical footprint against the labelled missing interval, offline."""
    def __init__(self,course,variant,hand):
        records=course['placements'][variant]['cones']
        detail=course['placements'][variant]['placement']['expanded_gap']
        ends=[c for c in records if c['row']==detail['row'] and
              c['station_m'] in (detail['from_station_m'],detail['to_station_m'])]
        layout=next(r['points'] for r in course['geometry']['rows'] if r['name']==detail['row'])
        curve=gap_points(*ends,layout)*[1.,hand]
        self.curved=RowClearance([curve])
        self.chord=RowClearance([curve[[0,-1]]])
        self.lower,self.upper=curve.min(axis=0)-1.5,curve.max(axis=0)+1.5
        self.curve_min=self.chord_min=math.inf
        self.curve_sampled=math.inf
        self.first_touch=None
        self.full_wall=None
        self.wall_min=self.wall_sampled=math.inf
        self.first_wall_touch=None
        self.samples=drive.clearance_samples

    def measure(self,poses,bounds,cones):
        result=self.samples(poses,bounds,cones)
        centers,directions,flanges,allowance=result
        hit=np.flatnonzero(flanges<=0)
        n=int(hit[0])+1 if len(hit) else len(centers)
        if self.full_wall is not None:
            gaps=self.full_wall.wall_distances(centers[:n],directions[:n])
            self.wall_min=min(self.wall_min,drive.swept_minimum(gaps,allowance[:n-1]))
            self.wall_sampled=min(self.wall_sampled,float(gaps.min()))
            touched=np.flatnonzero(gaps<=0.)
            if self.first_wall_touch is None and len(touched):
                self.first_wall_touch=centers[touched[0]].tolist()
        if np.all(centers[0]>=self.lower) and np.all(centers[0]<=self.upper):
            for shape,field in ((self.curved,'curve_min'),(self.chord,'chord_min')):
                gaps=shape.wall_distances(centers[:n],directions[:n])
                setattr(self,field,min(getattr(self,field),drive.swept_minimum(gaps,allowance[:n-1])))
                if field=='curve_min':
                    self.curve_sampled=min(self.curve_sampled,float(gaps.min()))
                    touched=np.flatnonzero(gaps<=0)
                    if len(touched) and self.first_touch is None:
                        i=int(touched[0])
                        self.first_touch=dict(body_xy=centers[i].tolist(),yaw_rad=math.atan2(directions[i,1],directions[i,0]),
                                              nearest_flange_clearance_m=float(flanges[i]))
        return result


def spawn_samples(key,variant,course):
    geometry=course['geometry']
    if key=='shuttle':
        for kind,end,offset in SHUTTLE_STARTS:
            yield f'{kind}_{end}_{offset:+.2f}',shuttle_start(geometry,variant,kind,end,offset)
    elif key=='split':
        scene=split_scene(variant,'authored',course)
        for start,s in split_loop.STARTS.items():
            for shift in OFFSETS:
                yield f'{start}_{shift:+.2f}',scene.spawn(s,shift)
    else:
        ref=drive.Reference(geometry['paths']['remembered'])
        for start,s in drive.STARTS.items():
            pose=drive.Pose(*geometry['car']) if start=='cold' else ref.start_pose(s)
            u=drive.unit_vector(pose.yaw)
            for shift in OFFSETS:
                yield f'{start}_{shift:+.2f}',drive.Pose(pose.x-u[1]*shift,pose.y+u[0]*shift,pose.yaw)


def geometry_one(key,variant):
    course=fixtures.archive(key)
    data=course['placements'][variant]
    geometry=course['geometry']
    records=data['cones']
    trees={'actual':cKDTree([c['xy'] for c in records])}
    paths=dict(geometry['paths'])
    if key=='shuttle':
        paths['shuttle_reverse']=paths['shuttle'][::-1]
    checks={}
    gap=GapAudit(course,variant,1)
    walls=(ShuttleClearance(records,geometry) if key=='shuttle'
           else RowClearance(surveyed_walls(records,geometry).values()))
    for name,points in paths.items():
        r=geom.check_path(points,trees,records)
        checks[name]=dict(length_m=r['length_m'],peak_steering_upper_rad=r['upper_bound_abs_steering_rad'],
                          clearance=r['actual'],positive_clearance_and_steering=r['passes'])
        rear,unit,_,allowance,_=geom.curve_geometry(points)
        centers=rear+drive.MID*unit
        mask=np.all((centers>=gap.lower)&(centers<=gap.upper),axis=1)
        ids=np.flatnonzero(mask)
        margins=np.full(len(centers),np.inf)
        for ix in np.array_split(ids,max(1,math.ceil(len(ids)/128))):
            if len(ix):
                margins[ix]=gap.curved.wall_distances(centers[ix],unit[ix])
        inside=mask[1:] & mask[:-1]
        if not inside.any():
            raise ValueError('Reference unexpectedly never reached the expanded gap')
        checks[name]['gap_curve_swept_lower_m']=float((np.minimum(margins[1:],margins[:-1])-allowance)[inside].min())
        distance=np.concatenate([walls.wall_distances(c,u) for c,u in
                                 zip(np.array_split(centers,200),np.array_split(unit,200))])
        checks[name]['physical_row_swept_lower_m']=drive.swept_minimum(distance,allowance)
    spawns={}
    for name,pose in spawn_samples(key,variant,course):
        result=geom.check_respawn([pose.x,pose.y,pose.yaw],trees,records)['actual']
        spawns[name]=dict(flange_clearance_m=result['signed_body_to_flange_m'],nearest_row=result['nearest_cone_row'],
                          driven_in_matrix=key!='s' or name.endswith('_+0.00'),
                          collision_free=result['signed_body_to_flange_m']>0.)
    lower=min(r['clearance']['min_swept_body_to_flange_lower_bound_m'] for r in checks.values())
    min_spawn=min(r['flange_clearance_m'] for r in spawns.values())
    return dict(course=key,variant=variant,seed=data['seed'],cones=len(records),profile=data['placement'],
                scene_sha256=drive.digest(fixtures.scene_path(f'{fixtures.PREFIX[key]}-{variant}')),
                routes=checks,starts=spawns,min_reference_clearance_m=lower,min_start_clearance_m=min_spawn,
                colliding_starts=[name for name,v in spawns.items() if not v['collision_free']],
                starts_below_25mm=[name for name,v in spawns.items() if v['flange_clearance_m']<.025],
                all_references_feasible=all(x['positive_clearance_and_steering'] and x['gap_curve_swept_lower_m']>0
                                            and x.get('physical_row_swept_lower_m',1.)>0 for x in checks.values()),
                meets_reference_50mm_and_all_checked_starts_25mm=lower>=.05 and min_spawn>=.025,
                meets_reference_50mm_and_driven_starts_25mm=lower>=.05 and
                    min(v['flange_clearance_m'] for v in spawns.values() if v['driven_in_matrix'])>=.025)


def shuttle_trial(variant,kind,end,offset,mode,source,course,*,adaptive=False,diagnose_gap=False):
    geometry=course['geometry']
    pose=shuttle_start(geometry,variant,kind,end,offset)
    state=ShuttleProgress(geometry)
    placement=course['placements'][variant]
    fixed=ShuttleClearance(placement['cones'],geometry,wall_records=placement.get('wall_cones'))
    gap_cone_index=cKDTree(fixed.cones) if diagnose_gap else None

    def observed_rows(points,base):
        """Offline survey association for exact geometric observations and cone estimates."""
        if not len(points):
            return {}
        c,s=math.cos(base.yaw),math.sin(base.yaw)
        world=np.asarray(points)@np.array([[c,s],[-s,c]])+[base.x,base.y]
        errors,nearest=gap_cone_index.query(world)
        if np.max(errors)>1e-7:
            raise ValueError('An ideal observation did not match the physical placement')
        return dict(Counter(placement['cones'][k]['row'] for k in nearest))

    chords=ShuttleClearance(course['placements'][variant]['cones'])
    gap=course['placements'][variant]['placement']['expanded_gap']
    row=next(r for r in geometry['rows'] if r['name']==gap['row'])
    gap_wall=drive.Reference(row['points'])
    gap_seen=False
    gap_s_min,gap_s_max=math.inf,-math.inf
    policy=drive.policy_class(source)(speed_m_per_s=drive.SPEED,adaptive=adaptive,offset_mode=mode)
    old=pose
    motors=drive.Actuators()
    traveled=stalled=0.
    margin=wall_margin=math.inf
    chord_margin=math.inf
    chord_contact=None
    first_stop=None
    hazard=None
    started=False
    outcome='time_limit'
    max_frames=2000 if kind=='trunk' else 500
    for frame in range(max_frames):
        obs=drive.observations(fixed.cones,pose)
        command=policy.step(drive.ego_delta(old,pose),obs,drive.DT)
        if command['state']=='driving':
            started=True
        elif started and first_stop is None:
            first_stop=dict(frame=frame,distance_m=traveled,reason=command['reason'])
            if diagnose_gap:
                cone_estimates=command['cone_estimates']
                b=PARAMS.boundary
                fresh=[t['xy'] for t in cone_estimates if t['unseen_s']<=PARAMS.row_evidence.fresh_age_s]
                row_window=[t['xy'] for t in cone_estimates if t['unseen_s']<=b.max_unseen_s
                            and b.min_x_m<=t['xy'][0]<=b.max_x_m and abs(t['xy'][1])<b.max_abs_y_m]
                first_stop.update(visible_by_row=observed_rows(obs,pose),fresh_by_row=observed_rows(fresh,pose),
                                  boundary_window_by_row=observed_rows(row_window,pose))
        old=pose
        pose,motors,samples,bounds=drive.advance(pose,motors,command['speed_m_per_s'],command['steering_rad'])
        centers,dirs,gaps,bounds=drive.clearance_samples(samples,bounds,fixed.cones)
        walls=fixed.wall_distances(centers,dirs)
        straight=chords.wall_distances(centers,dirs)
        hits=np.flatnonzero((gaps<=0.) | (walls<=0.))
        i=int(hits[0]) if len(hits) else len(gaps)-1
        margin=min(margin,drive.swept_minimum(gaps[:i+1],bounds[:i]))
        wall_margin=min(wall_margin,drive.swept_minimum(walls[:i+1],bounds[:i]))
        chord_margin=min(chord_margin,drive.swept_minimum(straight[:i+1],bounds[:i]))
        rear=centers[:i+1]-drive.MID*dirs[:i+1]
        near,j=gap_wall.tree.query(rear[-1])
        s=gap_wall.s[j]
        if near<=2.6 and gap['from_station_m']-3<=s<=gap['to_station_m']+3:
            gap_s_min,gap_s_max=min(gap_s_min,s),max(gap_s_max,s)
            gap_seen |= bool(gap['from_station_m']<=s<=gap['to_station_m'])
        traveled+=float(np.linalg.norm(np.diff(rear,axis=0),axis=1).sum())
        if chord_contact is None and (straight[:i+1]<=0.).any():
            chord_contact=dict(frame=frame,distance_m=traveled)
        for center,heading in zip(centers[:i+1],dirs[:i+1]):
            state.update(*center,math.atan2(heading[1],heading[0]))
        if len(hits):
            outcome='initial_overlap' if frame==i==0 else ('cone_contact' if gaps[i]<=0. else 'row_crossing')
            target=GapAudit(course,variant,1)
            hazard=dict(nearest_survey_row=fixed.nearest_row(centers[i],dirs[i]),flange_clearance_m=float(gaps[i]),
                        cone_contact=bool(gaps[i]<=0.),row_contact=bool(walls[i]<=0.),
                        distance_to_expanded_gap_curve_m=float(target.curved.wall_distances(centers[i],dirs[i])[0]))
            break
        if kind=='gap' and gap_seen and gap_s_min<=gap['from_station_m'] and gap_s_max>=gap['to_station_m']:
            if (end=='east' and s>=gap['to_station_m']+2.) or (end=='west' and s<=gap['from_station_m']-2.):
                outcome='completed'
                break
        if kind=='trunk' and state.round_trip or kind=='bulb' and state.visits:
            outcome='completed' if state.round_trip or state.visits[-1]['legal_return'] else 'wrong_arm_return'
            break
        stalled=stalled+drive.DT if command['state']=='stopped' and motors.speed_m_per_s<.001 else 0.
        if stalled>=3.-1e-8:
            outcome='stopped'
            break
    # The final capture used the pose before the last plant advance.
    terminal_visible_rows=observed_rows(obs,old) if diagnose_gap else None
    return dict(start=kind,end=end,lateral_offset_m=offset,offset_mode=mode,outcome=outcome,
                passed=outcome=='completed' and margin>0 and wall_margin>0,flange_clearance_m=margin,
                row_clearance_m=wall_margin,straight_chord_clearance_m=chord_margin,
                first_straight_chord_contact=chord_contact,travel_m=traveled,frames=frame+1,reason=command['reason'],
                first_hazard=hazard,terminal_visible_rows=terminal_visible_rows,
                rear_entered_gap_station_interval=gap_seen,
                rear_traversed_gap_station_interval=bool(gap_seen and gap_s_min<=gap['from_station_m'] and gap_s_max>=gap['to_station_m']),
                first_stop_after_motion=first_stop,terminal_body_xy_yaw=[*centers[i],math.atan2(dirs[i,1],dirs[i,0])],**state.summary())


def trial(job):
    key,variant,params,source=job
    course=fixtures.archive(key)
    if key=='s':
        start,side,mode=params
        audit=GapAudit(course,variant,1 if side=='left' else -1)
        rows=surveyed_walls(course['placements'][variant]['cones'],course['geometry'])
        reflection=[1.,1. if side=='left' else -1.]
        audit.full_wall=RowClearance([wall*reflection for wall in rows.values()])
        # Retain the hashable historic runner verbatim; inject the surveyed scene only into its offline adapter.
        with patch.object(drive,'survey',return_value=course),patch.object(drive,'clearance_samples',audit.measure):
            r=drive.simulate((variant,start,side,mode,source,None))
        row=dict(start=start,side=side,offset_mode=mode,outcome=r['outcome'],passed=r['clean_finish'] and audit.wall_min>0,
                 travel_m=r['rear_axle_travel_m'],end_station_m=r['end_station_m'],
                 flange_clearance_m=r['min_swept_body_to_cone_flange_lower_bound_m'],
                 all_row_swept_margin_m=audit.wall_min,all_row_sampled_margin_m=audit.wall_sampled,
                 first_all_row_body_contact_xy=audit.first_wall_touch,
                 first_stop_after_motion=r['first_stop_after_motion'],verified_rejoin=r['verified_three_metre_bilateral_run'],
                 closest=r['tightest_approach'],terminal_reason=r['last_decision']['reason'])
    elif key=='split':
        orientation,start,offset,mode=params
        audit=GapAudit(course,variant,1 if orientation=='authored' else -1)
        with patch.object(split_loop,'Scene',return_value=split_scene(variant,orientation,course)),patch.object(drive,'clearance_samples',audit.measure):
            r=split_loop.trial((variant,orientation,start,offset,mode,source))
        row=dict(start=start,orientation=orientation,lateral_offset_m=offset,offset_mode=mode,
                 outcome=r['outcome'],passed=r['passed'],travel_m=r['rear_axle_travel_m'],end_station_m=r['end_station_m'],
                 flange_clearance_m=r['flange_clearance_lower_m'],driver_branch=r['branch_driver_relative'],
                 outer_row_swept_margin_m=r['outside_boundary_clearance_lower_m'],divider_swept_margin_m=r['divider_line_clearance_lower_m'],
                 gate_or_path_violations=r['gate_or_path_violations'],first_stop_after_motion=r['first_stop_after_motion'],
                 first_hazard=r['first_hazard'],verified_rejoin=r['supported_outer_merge'],terminal_reason=r['last_reason'])
    else:
        row=shuttle_trial(variant,*params,source,course)
    if key in ('s','split'):
        row['gap_curve_swept_margin_m']=audit.curve_min if math.isfinite(audit.curve_min) else None
        row['gap_curve_sampled_margin_m']=audit.curve_sampled if math.isfinite(audit.curve_sampled) else None
        row['first_gap_curve_contact']=audit.first_touch
        row['gap_chord_swept_margin_m']=audit.chord_min if math.isfinite(audit.chord_min) else None
        if audit.curve_min<=0:
            row['passed']=False
        start_s=(drive.STARTS if key=='s' else split_loop.STARTS)[row['start']]
        g=course['placements'][variant]['placement']['expanded_gap']
        endpoints=[c['route_station_m'] for c in course['placements'][variant]['cones'] if c['row']==g['row']
                   and c['station_m'] in (g['from_station_m'],g['to_station_m'])]
        lo,hi=sorted(endpoints)
        row.update(rear_entered_gap_station_interval=start_s<=hi and row['end_station_m']>=lo,
                   rear_traversed_gap_station_interval=start_s<=lo and row['end_station_m']>=hi)
    return dict(course=key,variant=variant,**row)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('mode',choices=('geometry','drive'))
    p.add_argument('--courses',nargs='+',choices=fixtures.PREFIX,default=list(fixtures.PREFIX))
    p.add_argument('--variants',nargs='+',choices=fixtures.JITTER,default=list(fixtures.JITTER))
    p.add_argument('--policy',type=Path,default=drive.policy_source())
    p.add_argument('--jobs',type=int,default=8)
    p.add_argument('--output',type=Path,required=True)
    a=p.parse_args()
    cases=list(product(a.courses,a.variants))
    if a.mode=='geometry':
        data=[geometry_one(k,v) for k,v in cases]
    else:
        modes={'s':list(product(drive.STARTS,('left','right'),MODES)),
               'split':list(product(('authored','mirrored'),split_loop.STARTS,OFFSETS,MODES)),
               'shuttle':[(*start,mode) for start in SHUTTLE_STARTS for mode in MODES]}
        source=drive.policy_source(a.policy)
        with TemporaryDirectory(prefix='stress-verified-policy-') as root:
            if source.suffix=='.gz':
                snapshot=Path(root)/'policy.py'
                snapshot.write_bytes(gzip.decompress(source.read_bytes()))
                source=snapshot
            initial=drive.digest(source)
            tasks=[(k,v,params,str(source)) for k,v in cases for params in modes[k]]
            with ProcessPoolExecutor(max_workers=a.jobs) as workers:
                data=list(workers.map(trial,tasks))
            if drive.digest(source)!=initial:
                raise ValueError('Policy changed during the run')
    results=dict(survey_sha256=drive.digest(fixtures.SOURCE),runner_sha256=drive.digest(__file__),
                 fixtures_sha256=drive.digest(fixtures.__file__),shuttle_scorer_sha256=drive.digest(HERE/'shuttle.py'),
                 geometry_checker_sha256=drive.digest(geom.__file__),plant_sha256=drive.digest(drive.AUTONOMY/'plant.py'),
                 legacy_s_runner_sha256=drive.digest(drive.__file__),legacy_split_runner_sha256=drive.digest(split_loop.__file__),
                 split_gate_scorer_sha256=drive.digest(HERE.parent/'split_score.py'),
                 records=data)
    if a.mode=='drive':
        results.update(policy_sha256=initial,speed_m_per_s=drive.SPEED,control_hz=1/drive.DT,
                       plant_substeps_per_s=drive.SUBSTEPS_PER_S)
        for k,v in cases:
            rows=[r for r in data if (r['course'],r['variant'])==(k,v)]
            print(k,v,sum(r['passed'] for r in rows),'/',len(rows),dict(Counter(r['outcome'] for r in rows)),flush=True)
    a.output.write_text(json.dumps(results,indent=2,allow_nan=False)+'\n')


if __name__=='__main__':
    main()
