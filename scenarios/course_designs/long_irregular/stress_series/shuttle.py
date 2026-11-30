# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Score the two turnaround bulbs without exposing end coordinates or lane labels to the policy."""
import math
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import closed_loop as drive


class ShuttleProgress:
    """A valid visit passes the tip, then leaves via the opposite arm onto the common trunk."""
    def __init__(self,geometry):
        marks=geometry['landmarks']
        self.ends={}
        for tag in ('east','west'):
            mouth=np.asarray(marks[tag+'_mouth'])
            axis=np.asarray(marks[tag+'_center'])-mouth
            axis=axis/np.linalg.norm(axis)
            self.ends[tag]=(mouth,axis)
        self.start=None
        self.direction=None
        self.active=None
        self.visits=[]
        self.round_trip=False
        self.max_outward={tag:None for tag in self.ends}

    def update(self,x,y,yaw):
        direction=drive.unit_vector(yaw)
        rear=np.asarray((x,y))-drive.MID*direction
        if self.start is None:
            self.start,self.direction=rear,direction
        if len(self.visits)>=2 and self.visits[-1]['end']!=self.visits[-2]['end'] and all(v['legal_return'] for v in self.visits[-2:]):
            if np.linalg.norm(rear-self.start)<=.35 and direction@self.direction>.9:
                self.round_trip=True
        for tag,(mouth,axis) in self.ends.items():
            delta=rear-mouth
            q=float(delta@axis)
            lateral=float(axis[0]*delta[1]-axis[1]*delta[0])
            aligned=float(direction@axis)
            # A projection from another bend can land beyond the mouth's tangent.
            if abs(lateral)>2. or q<-.65:
                continue
            self.max_outward[tag]=max(q,self.max_outward[tag] if self.max_outward[tag] is not None else -math.inf)
            if self.active is None and q>=.15 and aligned>.5:
                self.active=dict(end=tag,entry_arm=None,exit_arm=None,apex_reached=False,legal_return=False)
            if self.active is None or self.active['end']!=tag:
                continue
            visit=self.active
            if 3.2<=q<=5.4 and abs(lateral)>.12:
                arm='left' if lateral>0 else 'right'
                if aligned>.55 and visit['entry_arm'] is None:
                    visit['entry_arm']=arm
                if aligned<-.55 and visit['apex_reached'] and visit['exit_arm'] is None:
                    visit['exit_arm']=arm
            if q>=7.75:
                visit['apex_reached']=True
            if q<=0. and aligned<-.55:
                visit['legal_return']=bool(visit['apex_reached'] and visit['entry_arm'] and visit['exit_arm']
                                           and visit['entry_arm']!=visit['exit_arm'])
                self.visits.append(visit)
                self.active=None

    def summary(self):
        return dict(completed_round_trip=self.round_trip,completed_turns=sum(v['legal_return'] for v in self.visits),
                    visits=self.visits,unfinished_visit=self.active,max_outward_m=self.max_outward)


def gap_points(a,b,layout):
    """Designed curve through a missing interval, matched continuously to displaced endpoints."""
    curve=np.asarray(layout)
    arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(curve,axis=0),axis=1))]
    s0,s1=a['station_m'],b['station_m']
    inside=(arc>s0+1e-8)&(arc<s1-1e-8)
    t=((arc[inside]-s0)/(s1-s0))[:,None]
    da=np.subtract(a['xy'],a['nominal'])
    db=np.subtract(b['xy'],b['nominal'])
    return np.vstack((a['xy'],curve[inside]+(1.-t)*da+t*db,b['xy']))


def surveyed_walls(records,geometry=None):
    grouped={}
    for c in records:
        grouped.setdefault(c['row'],[]).append(c)
    layouts={r['name']:r['points'] for r in geometry['rows']} if geometry is not None else {}
    rows={}
    for name,ordered in grouped.items():
        points=[ordered[0]['xy']]
        for a,b in zip(ordered,ordered[1:]):
            if name in layouts and b['long_gap_before']:
                points.extend(gap_points(a,b,layouts[name])[1:-1])
            points.append(b['xy'])
        rows[name]=np.asarray(points)
    return rows


class RowClearance:
    """Exact oriented rectangle distance to a collection of surveyed line segments."""
    def __init__(self,walls):
        segments=np.concatenate([np.stack((w[:-1],w[1:]),axis=1) for w in map(np.asarray,walls)])
        self.starts=segments[:,0]
        self.delta=segments[:,1]-segments[:,0]
        self.squared=(self.delta*self.delta).sum(axis=1)
        self.segments=segments

    def wall_distances(self,centers,directions):
        centers,directions=np.atleast_2d(centers,directions)
        # Account for the full block extent, including long frames from captured drives.
        limit=1.+np.max(np.linalg.norm(centers-centers[0],axis=1))
        diff=centers[0]-self.starts
        fraction=np.clip(np.sum(diff*self.delta,axis=1)/self.squared,0,1)
        nearby=np.linalg.norm(diff-fraction[:,None]*self.delta,axis=1)<=limit
        if not np.any(nearby):
            nearby=np.ones(len(self.starts),bool)
        segments=self.segments[nearby]
        vertices=drive.body_coordinates(segments.reshape(-1,2),centers,directions).reshape(len(centers),len(segments),2,2)
        p,q=vertices[:,:,0],vertices[:,:,1]
        d=q-p
        begin,end=np.zeros(p.shape[:2]),np.ones(p.shape[:2])
        hit=np.ones(p.shape[:2],bool)
        margin=np.minimum(drive.rectangle_distance(p),drive.rectangle_distance(q))
        norm=self.squared[nearby]
        for j,r in enumerate((drive.HALF_LENGTH,drive.HALF_WIDTH)):
            parallel=abs(d[:,:,j])<1e-12
            hit &= ~(parallel & (abs(p[:,:,j])>r))
            denom=np.where(parallel,1.,d[:,:,j])
            a,b=(-r-p[:,:,j])/denom,(r-p[:,:,j])/denom
            begin=np.maximum(begin,np.where(parallel,-np.inf,np.minimum(a,b)))
            end=np.minimum(end,np.where(parallel,np.inf,np.maximum(a,b)))
        for sx in (-drive.HALF_LENGTH,drive.HALF_LENGTH):
            for sy in (-drive.HALF_WIDTH,drive.HALF_WIDTH):
                offset=[sx,sy]-p
                u=np.clip(np.sum(offset*d,axis=2)/norm,0,1)
                margin=np.minimum(margin,np.linalg.norm(offset-u[:,:,None]*d,axis=2))
        return np.where(np.any(hit & (begin<=end),axis=1),0.,margin.min(axis=1))

class ShuttleClearance(RowClearance):
    """Bridge deliberate missing intervals using the intended curve when a geometry is provided."""
    def __init__(self,records,geometry=None,*,wall_records=None):
        rows=surveyed_walls(records if wall_records is None else wall_records,geometry)
        self.labeled_walls=dict(rows)
        left,right=rows.pop('left outer'),rows.pop('right outer')
        self.labeled_walls['west outer seam']=[left[0],right[0]]
        self.labeled_walls['east outer seam']=[left[-1],right[-1]]
        outer=np.vstack((left,right[::-1],left[0]))
        super().__init__([outer,*rows.values()])
        self.cones=np.array([c['xy'] for c in records])

    def nearest_row(self,center,direction):
        return min(self.labeled_walls,
                   key=lambda tag:RowClearance([self.labeled_walls[tag]]).wall_distances(center,direction)[0])
