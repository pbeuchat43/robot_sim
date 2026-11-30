# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Matched stress fixtures. This stdlib-only module is used for scene and survey lookup."""
from functools import lru_cache
import gzip
from bisect import bisect_right
import json
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent
SOURCE = HERE.parent / 'surveys.json.gz'
PREFIX = {'s':'variable-s', 'split':'split-rejoin', 'shuttle':'double-turnaround'}
JITTER = {'j05':.05, 'j08':.08, 'j12':.12, 'gap3':.08, 'gap4':.08, 'gap6':.08}
TARGET = {'gap3':3., 'gap4':4., 'gap6':6.}
COURSES = {f'{name}-{v}':(key,v) for key,name in PREFIX.items() for v in JITTER}

ORIGINAL_COURSES = {f'{name}-{v}': (key,v) for key,name in PREFIX.items() for v in ('clean','regular','stress')}
ALL_COURSES = {**ORIGINAL_COURSES, **COURSES}


@lru_cache(maxsize=1)
def original():
    with gzip.open(SOURCE,'rt') as stream:
        return json.load(stream)['courses']


def expand_gap(records, gap, target):
    """Keep the event centered and remove adjacent cones only until the requested minimum is met."""
    row = [r for r in records if r['row']==gap['row']]
    end = next(i for i,c in enumerate(row) if c['long_gap_before'])
    a,b=end-1,end
    center=gap['anchor_station_m']
    while row[b]['station_m']-row[a]['station_m']<target:
        options=[]
        if a>0:
            options.append((abs((row[a-1]['station_m']+row[b]['station_m'])/2-center),a-1,b))
        if b+1<len(row):
            options.append((abs((row[a]['station_m']+row[b+1]['station_m'])/2-center),a,b+1))
        if not options:
            raise ValueError(f"Target {target} longer than {gap['row']}")
        _,a,b=min(options)
    removed=[r['source_index'] for r in row[a+1:b]]
    detail=dict(row=gap['row'],from_station_m=row[a]['station_m'],to_station_m=row[b]['station_m'],
                gap_m=row[b]['station_m']-row[a]['station_m'],removed_source_indices=removed)
    return detail


def placement(key,variant):
    stress=original()[key]['placements']['stress']
    named_gaps=[r['long_gap'] for r in stress['placement']['rows'] if r['long_gap']]
    longest=max(named_gaps,key=lambda g:g['gap_m'])
    records=[]
    for i,source in enumerate(stress['cones']):
        jitter=source['jitter_m']*JITTER[variant]/.15
        prior=source['knock_m']
        knock=math.copysign(.05+(.12-.05)*(abs(prior)-.15)/(.60-.15),prior) if prior else 0.
        xy=[p+(jitter+knock)*v for p,v in zip(source['nominal'],source['normal'])]
        records.append(dict(source,xy=xy,jitter_m=jitter,knock_m=knock,source_index=i))
    detail=expand_gap(records,longest,TARGET.get(variant,0.))
    remove=set(detail['removed_source_indices'])
    records=[c for c in records if c['source_index'] not in remove]
    previous={}
    for c in records:
        row=c['row']
        c['gap_before_m']=c['station_m']-previous[row] if row in previous else None
        if row==detail['row']:
            c['long_gap_before']=c['station_m']==detail['to_station_m']
        previous[row]=c['station_m']
    gap_list=[detail if g['row']==detail['row'] else g for g in named_gaps]
    return dict(scene=f'{PREFIX[key]}-{variant}.usda',seed=stress['seed'],severity=variant,cones=records,
                placement=dict(jitter_half_range_m=JITTER[variant],knock_range_m=[.05,.12],
                               source_stress_scene=stress['scene'],long_gaps=gap_list,
                               expanded_gap=detail,requested_gap_m=TARGET.get(variant),
                               knocked_cone_count=sum(bool(c['knock_m']) for c in records)))


@lru_cache(maxsize=3)
def archive(key):
    return dict(geometry=original()[key]['geometry'],placements={v:placement(key,v) for v in JITTER})


def scene_path(name):
    key,variant=COURSES[name]
    return HERE / archive(key)['placements'][variant]['scene']


@lru_cache(maxsize=1)
def shuttle_stations():
    points=original()['shuttle']['geometry']['paths']['shuttle']
    stations=[0.]
    for a,b in zip(points,points[1:]):
        stations.append(stations[-1]+math.dist(a,b))
    return points,stations


def shuttle_pose(name,station=None,lateral=0.,heading_offset=0.,mirror=False):
    """Station is rear-axle arc length around the archived closed loop; output is body-center FLU yaw."""
    if ALL_COURSES[name][0]!='shuttle':
        raise ValueError(f'{name} is not a shuttle fixture')
    points,stations=shuttle_stations()
    s=0. if station is None else float(station)
    if not 0.<=s<=stations[-1]+1e-9:
        raise ValueError(f'Shuttle station must lie in [0,{stations[-1]:.3f}] m')
    i=min(bisect_right(stations,s)-1,len(points)-2)
    a,b=points[i:i+2]
    u=(s-stations[i])/(stations[i+1]-stations[i])
    x,y=[p+u*(q-p) for p,q in zip(a,b)]
    heading=math.atan2(b[1]-a[1],b[0]-a[0])
    if station is None:
        cx,cy,heading=original()['shuttle']['geometry']['car']
        x,y=cx-.16*math.cos(heading),cy-.16*math.sin(heading)
    if mirror:
        y,heading=-y,-heading
    yaw=heading+heading_offset
    return (x-lateral*math.sin(heading)+.16*math.cos(yaw),
            y+lateral*math.cos(heading)+.16*math.sin(yaw),yaw)


def build():
    """USD overlays reuse the closed-loop source scene, keeping stable instance IDs when cones are removed."""
    from pxr import Usd, UsdGeom
    for name,(key,v) in COURSES.items():
        data=archive(key)['placements'][v]
        records={c['source_index']:c for c in data['cones']}
        template=original()[key]['placements']['stress']
        layer=['#usda 1.0','(','    customLayerData = {','        dictionary cameraSettings = {',
               '            string boundCamera = "/World/Overview"','        }','    }',
               '    defaultPrim = "World"','    metersPerUnit = 1','    upAxis = "Z"',
               f'    subLayers = [@../{template["scene"]}@]',')','','over "World"','{','    over "Cones"','    {']
        for i in range(len(template['cones'])):
            prim=f'Cone{i+1:03d}'
            if i not in records:
                layer.extend([f'        over "{prim}" (active = false) {{}}'])
                continue
            x,y=records[i]['xy']
            layer.extend([f'        over "{prim}"', '        {', f'            double3 xformOp:translate = ({x:.12f}, {y:.12f}, 0)', '        }'])
        path=scene_path(name)
        path.write_text('\n'.join(layer+['    }','}','']))
        stage=Usd.Stage.Open(str(path))
        if stage.GetCompositionErrors():
            raise ValueError(str(stage.GetCompositionErrors()))
        cache=UsdGeom.XformCache()
        children=stage.GetPrimAtPath('/World/Cones').GetChildren()
        if len(children)!=len(records):
            raise ValueError(f'{name}: composed cone count mismatch')
        for prim in children:
            r=records[int(prim.GetName()[4:])-1]
            pose=cache.GetLocalToWorldTransform(prim).ExtractTranslation()
            if math.dist(pose,[*r['xy'],0])>1e-8 or not prim.IsInstance():
                raise ValueError(f'{name}: cone transform or instance mismatch')
        if not stage.GetPrimAtPath('/World/Robot/front_camera_mount/front_camera_optical/Camera'):
            raise ValueError(f'{name}: camera missing')


if __name__=='__main__':
    build()
