"""Independent survey geometry and decision metrics for the winding split course.

The policy receives no object from this module. Inputs are logged policy decisions,
body poses, and optionally noisy physical course locations to match against the survey.
"""
from collections import Counter
from functools import lru_cache
import gzip
import json
import math
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

import closed_loop as drive

HERE = Path(__file__).resolve().parent
POLE_RANGE = (22.,36.)
WIDTH_RANGE = (24.,34.)
MERGED = 41.5
FULL_WIDTH_LIMIT = 1.5
ROW_LABELS = ('left outer','right outer','shared divider')

def cross(a,b):
    return a[...,0]*b[...,1]-a[...,1]*b[...,0]


def crosses_polyline(path, boundary):
    """Closed-segment intersections in the plane, including contact at endpoints."""
    path, boundary = np.asarray(path), np.asarray(boundary)
    if len(path)<2 or len(boundary)<2:
        return False
    a, b = path[:-1,None], boundary[None,:-1]
    v, w = np.diff(path,axis=0)[:,None], np.diff(boundary,axis=0)[None,:]
    vv = np.sum(v*v,axis=-1)
    ww = np.sum(w*w,axis=-1)
    valid = (vv>1e-14) & (ww>1e-14)
    diff = b-a
    det = cross(v,w)
    parallel = np.abs(det)<=1e-10
    safe = np.where(parallel,1.,det)
    t, u = cross(diff,w)/safe, cross(diff,v)/safe
    crossing = ~parallel & (t>=-1e-8) & (t<=1.+1e-8) & (u>=-1e-8) & (u<=1.+1e-8)
    t0 = np.sum(diff*v,axis=-1)/np.maximum(vv,1e-14)
    t1 = t0 + np.sum(w*v,axis=-1)/np.maximum(vv,1e-14)
    overlap = parallel & (np.abs(cross(diff,v))<=1e-10) & (np.minimum(t0,t1)<=1.) & (np.maximum(t0,t1)>=0.)
    return bool(np.any(valid & (crossing | overlap)))


def gate_class(first,second):
    if first==second:
        return 'same_row'
    if 'shared divider' not in (first,second):
        return 'both_outer'
    return 'upper' if 'left outer' in (first,second) else 'lower'


def relative_branch(branch,handedness):
    if branch is None:
        return None
    return 'left' if (branch=='upper') == (handedness==1) else 'right'


def world_points(local, pose):
    c,s=math.cos(pose.yaw),math.sin(pose.yaw)
    return np.asarray(local) @ [[c,s],[-s,c]]+[pose.x,pose.y]


@lru_cache(maxsize=1)
def split_survey():
    with gzip.open(HERE/'surveys.json.gz','rt',encoding='utf-8') as fp:
        return json.load(fp)['courses']['split']


class Scene:
    def __init__(self,level,orientation='authored',match_tolerance_m=.0001,ambiguity_m=0.,*,survey=None):
        if survey is None:
            survey=split_survey()
        geom=survey['geometry']
        self.hand=1 if orientation=='authored' else -1
        reflection=np.array([1.,self.hand])
        middle=(np.asarray(geom['paths']['upper'])+geom['paths']['lower'])*.5
        self.ref=drive.Reference(middle*reflection)
        placement=survey['placements'][level]
        records=placement['cones']
        self.cones=np.asarray([c['xy'] for c in records])*reflection
        self.labels=np.asarray([c['row'] for c in records])
        self.tree=cKDTree(self.cones)
        physical_rows = {k:self.cones[self.labels==k] for k in ROW_LABELS}
        self.rows = physical_rows
        wall_records = placement.get('wall_cones', records)
        if 'wall_cones' in placement:
            self.rows = {label:np.array([c['xy'] for c in wall_records if c['row']==label])*reflection for label in ROW_LABELS}
        if 'expanded_gap' in placement['placement']:
            from stress_series.shuttle import surveyed_walls
            self.rows = {k:wall*reflection for k,wall in surveyed_walls(wall_records,geom).items()}
        self.divider=self.rows['shared divider']
        self.match_tolerance_m=match_tolerance_m
        self.ambiguity_m=ambiguity_m
        self.row_trees=[cKDTree(physical_rows[label]) for label in ROW_LABELS]

    def branch_samples(self,centers,directions):
        """Rear station, signed rear offset and signed body margin; positive is driver-left."""
        centers,directions=np.atleast_2d(centers,directions)
        stations=self.ref.stations(centers-drive.MID*directions)
        signed=np.full(len(stations),np.nan)
        line=np.full(len(stations),np.nan)
        active=(stations>=21.) & (stations<=37.)
        if active.any():
            signed[active],line[active]=drive.wall_gaps(centers[active],directions[active],self.divider,-1)
            # At the collinear extension of a finite end, the signed side is
            # undefined. Resolve the unsigned body distance with a 1 nm shift.
            zero=(signed==0.) & (line==0.)
            if zero.any():
                normal=np.column_stack((-directions[zero,1],directions[zero,0]))
                _,near=drive.wall_gaps(centers[zero]+1e-9*normal,directions[zero],self.divider,-1.)
                line[zero]=np.maximum(np.abs(near)-1e-9,0.)
        return stations,signed,line

    def width_at(self,station,branch_authored):
        """Installed width across the local spine normal, using physical cone-center polylines."""
        pose=self.ref.start_pose(station)
        tangent=drive.unit_vector(pose.yaw)
        center=np.array([pose.x,pose.y])-drive.MID*tangent
        normal=np.array([-tangent[1],tangent[0]])
        outer='left outer' if branch_authored=='upper' else 'right outer'
        offsets=[]
        for wall in (self.divider,self.rows[outer]):
            along=(wall-center)@tangent
            candidates=np.flatnonzero((along[1:]*along[:-1]<=0.) & (np.abs(np.diff(along))>1e-12))
            if not len(candidates):
                return None
            f=along[candidates]/(along[candidates]-along[candidates+1])
            points=wall[candidates]+f[:,None]*(wall[candidates+1]-wall[candidates])
            cross_offsets=(points-center)@normal
            offsets.append(float(cross_offsets[np.argmin(abs(cross_offsets))]))
        return abs(offsets[1]-offsets[0])

    def spawn(self,station,offset):
        pose=self.ref.start_pose(station)
        return drive.Pose(pose.x-offset*math.sin(pose.yaw),pose.y+offset*math.cos(pose.yaw),pose.yaw)

    def gates(self,decision,pose):
        """Match logged gate endpoints to actual cone IDs. Nothing here enters the planner."""
        gates=decision.get('gate_cone_ids',[])
        if not gates:
            return []
        cone_estimates={t['cone_id']:t['xy'] for t in decision['cone_estimates']}
        local=np.array([cone_estimates[i] for gate in gates for i in gate])
        positions=world_points(local,pose)
        distances,indices=self.tree.query(positions)
        certain=distances<=self.match_tolerance_m
        if self.ambiguity_m>0.:
            by_row=np.sort(np.column_stack([tree.query(positions)[0] for tree in self.row_trees]),axis=1)
            certain &= by_row[:,1]-by_row[:,0]>=self.ambiguity_m
        midpoints=np.mean(self.cones[indices].reshape(-1,2,2),axis=1)
        stations=self.ref.stations(midpoints)
        reach=np.linalg.norm(np.mean(local.reshape(-1,2,2),axis=1)-[-drive.MID,0.],axis=1)
        result=[]
        for gate_s,d,(i,j),matched in zip(stations,reach,indices.reshape(-1,2),certain.reshape(-1,2)):
            kind=gate_class(self.labels[i],self.labels[j]) if matched.all() else 'unmatched'
            blocked=(kind=='both_outer' and POLE_RANGE[0]-1.<gate_s<POLE_RANGE[1]+1.
                     and crosses_polyline(self.cones[[i,j]],self.divider))
            result.append((float(gate_s),float(d),kind,bool(blocked)))
        return result


def local_wall(wall, centers):
    """Keep the segments beside the entire subarc, independently of survey sampling density."""
    first = centers[0]
    index = int(np.argmin(np.linalg.norm(wall-first,axis=1)))
    arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(wall,axis=0),axis=1))]
    distance = 1. + np.max(np.linalg.norm(centers-first,axis=1))
    lo = max(0, np.searchsorted(arc, arc[index]-distance)-1)
    hi = min(len(wall), np.searchsorted(arc, arc[index]+distance, side='right')+1)
    return wall[lo:hi]


def summary(values):
    if not values:
        return None
    return dict(samples=len(values),median_m=float(np.median(values)),min_m=float(min(values)),
                max_m=float(max(values)),p95_absolute_error_from_1m_m=float(np.percentile(np.abs(np.asarray(values)-1.),95)))


def state_change(items,value,station):
    if not items or items[-1]['value']!=value:
        items.append(dict(station_m=round(float(station),4),value=value))


class Decisions:
    def __init__(self):
        self.modes, self.bad = Counter(),Counter()
        self.plans, self.occupancy = [],[]
        self.gate_types=Counter()
        self.first_bad={}
        self.measured,self.remembered,self.actual_width=[],[],[]
        self.width_errors=[]
        self.width_modes=Counter()
        self.width_above_midpoint=0
        self.merge_start=self.verified_merge=None
        self.fork_jump=self.merge_jump=0.
        self.previous_steer=0.
        self.started=False
        self.initial_first_drive=None
        self.stop_after=None
        self.wide_recovery_stations=[]

    def flag(self,kind,station):
        self.bad[kind]+=1
        self.first_bad.setdefault(kind,round(float(station),4))

    def observe(self,scene,decision,pose,station,frame):
        running=decision['state']=='driving'
        mode=decision['path_mode'] if running else 'stopped'
        self.modes[mode]+=1
        if decision.get('wide_gate_recovery'):
            self.wide_recovery_stations.append(float(station))
        if running:
            self.started=True
            if self.initial_first_drive is None:
                self.initial_first_drive=frame
        elif self.started and self.stop_after is None:
            self.stop_after=dict(station_m=float(station),frame=frame,reason=decision['reason'])
        delta=math.degrees(abs(decision['steering_rad']-self.previous_steer))
        self.previous_steer=decision['steering_rad']
        if 17.<=station<=25.:
            self.fork_jump=max(self.fork_jump,delta)
        if 34.<=station<=42.:
            self.merge_jump=max(self.merge_jump,delta)
        gates=scene.gates(decision,pose) if running else []
        branches=set()
        near=set()
        for gate_s,reach,kind,blocked in gates:
            if blocked:
                self.flag('outer_gate_crosses_physical_divider',station)
                if reach<=decision['lookahead_m']+.75:
                    self.flag('near_outer_gate_crosses_physical_divider',station)
            if 22.2<=gate_s<=35.8:
                self.gate_types[kind]+=1
                if kind in ('upper','lower'):
                    branches.add(kind)
                    if reach<=decision['lookahead_m']+.75:
                        near.add(kind)
                else:
                    self.flag('unmatched_divided_gate' if kind=='unmatched' else 'invalid_gate_in_divided_zone',station)
        if len(branches)>1:
            self.flag('selected_gates_from_both_passages',station)
        if len(near)==1:
            state_change(self.plans,next(iter(near)),station)
        if running and 17.<=station<=37. and len(decision['path'])>=2:
            path=world_points(decision['path'],pose)
            if crosses_polyline(path,scene.divider):
                self.flag('selected_path_crosses_divider',station)
        if WIDTH_RANGE[0]<=station<=WIDTH_RANGE[1]:
            centers=np.array([[pose.x,pose.y]])
            _,offset,body=scene.branch_samples(centers,drive.unit_vector([pose.yaw]))
            if abs(body[0])>0:
                branch='upper' if scene.hand*offset[0]>0 else 'lower'
                width=scene.width_at(station,branch)
                if width is not None:
                    self.actual_width.append(width)
                    if decision.get('measured_width_m') is not None:
                        self.width_errors.append(decision['measured_width_m']-width)
            self.width_modes[mode]+=1
            if decision.get('measured_width_m') is not None:
                self.measured.append(decision['measured_width_m'])
            if decision.get('remembered_width_m') is not None:
                self.remembered.append(decision['remembered_width_m'])
                if decision['remembered_width_m']>=FULL_WIDTH_LIMIT:
                    self.width_above_midpoint+=1
        # Validate every gate in the ordinary outer-to-outer corridor after rejoining.
        if station>=MERGED and self.verified_merge is None:
            backed=bool(gates) and all(kind=='both_outer' for _,_,kind,_ in gates)
            if not backed:
                self.merge_start=None
            else:
                if self.merge_start is None:
                    self.merge_start=station
                if station-self.merge_start >= 2.:
                    self.verified_merge=dict(first_station_m=float(self.merge_start),last_station_m=float(station))


def oriented_body_segment(centers,directions,wall,side):
    return drive.wall_gaps(centers,directions,local_wall(wall,centers),side)
