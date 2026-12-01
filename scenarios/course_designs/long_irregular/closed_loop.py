"""Drive the variable-width S course using unlabeled ideal cone observations and the limited plant.

Run using a Python environment with NumPy and SciPy. Use --modes baseline with
--policy-file pointing at a saved pre-change policy.py to reproduce the baseline.
"""
import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
import gzip
import hashlib
import importlib.util
from itertools import product
import json
import math
from pathlib import Path
import sys

import numpy as np
from scipy.spatial import cKDTree

HERE = Path(__file__).resolve().parent
AUTONOMY = HERE.parents[2] / 'autonomy'
sys.path.insert(0, str(AUTONOMY))
from _installed_policy import policy_source
from plant import Actuators, Pose, SUBSTEPS_PER_S, WHEELBASE_M, arc, step

DT = .1
SPEED = 1.
HALF_LENGTH, HALF_WIDTH = .280, .145
MID = WHEELBASE_M / 2
BODY_RADIUS = math.hypot(HALF_LENGTH + MID, HALF_WIDTH)
FLANGE = .0425
STARTS = {'entry': 0., 'approach': 12., 'wide_approach': 18., 'cold': 28.}
CORE = (28., 50.)  # Both physical ends of the missing row are outside the observation fan.
AFTER_REJOIN = 58.


def unit_vector(yaw):
    return np.stack((np.cos(yaw), np.sin(yaw)), axis=-1)


def ego_delta(previous, current):
    """Relative base-midpoint displacement in the previous FLU frame, as in the VO interface."""
    dx, dy = current.x - previous.x, current.y - previous.y
    c, s = math.cos(previous.yaw), math.sin(previous.yaw)
    return [c*dx+s*dy, -s*dx+c*dy, math.remainder(current.yaw-previous.yaw, math.tau)]


def observations(cones, base):
    """Return exact anonymous centers in the same forward fan as the prescribed-pose replay."""
    c, s = math.cos(base.yaw), math.sin(base.yaw)
    local = (cones-[base.x,base.y]) @ [[c,-s],[s,c]]
    x, y = local.T
    visible = local[(x>=.25) & (x<=4.) & (np.abs(y)<=x)]
    # Sorting by range removes the survey's row-grouped storage order.
    return visible[np.argsort(np.einsum('ij,ij->i',visible,visible),kind='stable')]


def body_coordinates(points, centers, directions):
    delta = points[None,:,:] - centers[:,None,:]
    c, s = directions[:,0,None], directions[:,1,None]
    return np.stack((c*delta[:,:,0]+s*delta[:,:,1], -s*delta[:,:,0]+c*delta[:,:,1]), axis=-1)


def rectangle_distance(local):
    q = np.abs(local) - [HALF_LENGTH,HALF_WIDTH]
    return np.linalg.norm(np.maximum(q,0.),axis=-1) + np.minimum(np.max(q,axis=-1),0.)


def cone_gaps(centers, directions, cones):
    return np.min(rectangle_distance(body_coordinates(cones,centers,directions)),axis=1) - FLANGE


def wall_gaps(centers, directions, wall, side):
    """Signed inward rear offset and whole-body margin to the physical cone-row polyline.

    The measured row is oriented with increasing course station. A negative
    rear offset means the rear axle is on the exterior side. A segment through
    the body has zero body margin even if all cone centers are outside it.
    """
    starts, vectors = wall[:-1], np.diff(wall,axis=0)
    squared = np.einsum('ij,ij->i',vectors,vectors)
    rear = centers-MID*directions
    difference = rear[:,None,:]-starts
    fraction = np.clip(np.einsum('ijk,jk->ij',difference,vectors)/squared,0.,1.)
    separation = difference-fraction[:,:,None]*vectors
    lengths = np.linalg.norm(separation,axis=2)
    nearest = np.argmin(lengths,axis=1)
    index = np.arange(len(centers))
    tangent = vectors[nearest]
    d = separation[index,nearest]
    inward = np.sign(-side*(tangent[:,0]*d[:,1]-tangent[:,1]*d[:,0]))
    offset = inward * lengths[index,nearest]

    vertices = body_coordinates(wall,centers,directions)
    end_gap = np.maximum(rectangle_distance(vertices),0.).min(axis=1)
    start, end = vertices[:,:-1], vertices[:,1:]
    segment = end-start
    # Clip each row segment against both axes of the rectangle.
    low, high = np.zeros(start.shape[:2]), np.ones(start.shape[:2])
    intersects = np.ones(start.shape[:2],dtype=bool)
    for axis,extent in enumerate((HALF_LENGTH,HALF_WIDTH)):
        origin, diff = start[:,:,axis], segment[:,:,axis]
        parallel = np.abs(diff)<1e-12
        intersects &= ~(parallel & (np.abs(origin)>extent))
        safe = np.where(parallel,1.,diff)
        a, b = (-extent-origin)/safe, (extent-origin)/safe
        low = np.maximum(low,np.where(parallel,-np.inf,np.minimum(a,b)))
        high = np.minimum(high,np.where(parallel,np.inf,np.maximum(a,b)))
    intersects &= low<=high

    # Disjoint segment-to-rectangle distance is attained at a segment endpoint
    # or at a rectangle corner projected onto the segment.
    gap = end_gap
    for x,y in product((-HALF_LENGTH,HALF_LENGTH),(-HALF_WIDTH,HALF_WIDTH)):
        delta = [x,y]-start
        u = np.clip(np.einsum('ijk,ijk->ij',delta,segment)/squared,0.,1.)
        gap = np.minimum(gap,np.linalg.norm(delta-u[:,:,None]*segment,axis=2).min(axis=1))
    return offset, np.where(intersects.any(axis=1),0.,inward*gap)


class Reference:
    """Survey-only start placement and progress projection. The policy never sees this object."""
    def __init__(self, points):
        self.points = np.asarray(points,dtype=float)
        self.ds = np.linalg.norm(np.diff(self.points,axis=0),axis=1)
        self.s = np.r_[0.,np.cumsum(self.ds)]
        self.dirs = np.diff(self.points,axis=0)/self.ds[:,None]
        self.tree = cKDTree(self.points)

    def start_pose(self, station):
        i = min(np.searchsorted(self.s,station,side='right')-1,len(self.ds)-1)
        direction = self.dirs[i]
        center = self.points[i] + (station-self.s[i]+MID)*direction
        return Pose(*center,math.atan2(direction[1],direction[0]))

    def stations(self, rear):
        near = self.tree.query(rear)[1]
        indices = np.clip(np.stack((near-1,near),axis=1),0,len(self.ds)-1)
        delta = rear[:,None,:] - self.points[indices]
        tangents = self.dirs[indices]
        along = np.clip(np.einsum('ijk,ijk->ij',delta,tangents),0.,self.ds[indices])
        error = delta - along[:,:,None]*tangents
        best = np.argmin(np.einsum('ijk,ijk->ij',error,error),axis=1)
        idx = np.arange(len(rear))
        return self.s[indices[idx,best]] + along[idx,best]


def verified_gates(decision, base, cone_tree, cone_rows):
    """Match every chosen gate to opposite surveyed rows, strictly for post-run scoring."""
    gates = decision.get('gate_track_ids', [])
    if not gates:
        return False
    tracks = {t['id']:t['xy'] for t in decision['tracks']}
    local = np.asarray([tracks[i] for gate in gates for i in gate])
    c, s = math.cos(base.yaw), math.sin(base.yaw)
    world = local @ [[c,s],[-s,c]] + [base.x,base.y]
    errors, matched = cone_tree.query(world)
    if np.any(errors > 1e-4):
        return False
    pairs = cone_rows[matched].reshape(-1,2)
    return bool(np.all(pairs[:,0] != pairs[:,1]))


def sustained_rejoin(handover):
    """First 3 m of continuous, physically grounded bilateral commands after station 55."""
    start = None
    for i, (station, valid, _, _) in enumerate(handover):
        if station < 55 or not valid:
            start = None
            continue
        if start is None:
            start = i
        length = station-handover[start][0]
        if length >= 3. and i-start+1 >= 5:
            return dict(first_station_m=handover[start][0],last_station_m=station,
                        distance_m=length,frames=i-start+1)
    return None


def advance(base, actuators, speed, steer):
    """Sample every limited-plant substep of a single controller interval."""
    count = math.ceil(DT*SUBSTEPS_PER_S)
    h = DT/count
    poses, bounds = [base], []
    for _ in range(count):
        previous, old_speed = base, actuators.speed_m_s
        base, actuators = step(base,actuators,speed,steer,h,'limited')
        dist = h*(old_speed+actuators.speed_m_s)/2.
        bounds.append(.5*(dist+BODY_RADIUS*abs(base.yaw-previous.yaw)))
        poses.append(base)
    return base, actuators, poses, np.asarray(bounds)


def swept_minimum(samples, bounds):
    """Distance to the fixed scene is 1-Lipschitz in vehicle point motion."""
    return float(np.min(np.minimum(samples[:-1],samples[1:])-bounds)) if len(bounds) else float(samples[0])


def clearance_samples(poses, bounds, cones):
    """Refine exact constant-curvature subarcs when ordinary sampling cannot certify a gap."""
    center = np.array([poses[0].x,poses[0].y])
    nearby = cones[np.linalg.norm(cones-center,axis=1)<2.5]
    for depth in range(3):
        centers = np.array([(p.x,p.y) for p in poses])
        directions = unit_vector(np.array([p.yaw for p in poses]))
        gaps = cone_gaps(centers,directions,nearby if len(nearby) else cones)
        if gaps.max()>1.5 and len(nearby)<len(cones):
            gaps = cone_gaps(centers,directions,cones)
        if swept_minimum(gaps,bounds)>0 or depth==2:
            return centers,directions,gaps,bounds
        finer = [poses[0]]
        for a,b,allowance in zip(poses,poses[1:],bounds):
            yaw_change = b.yaw-a.yaw
            distance = 2*allowance-BODY_RADIUS*abs(yaw_change)
            curvature = yaw_change/distance if distance>0 else 0.
            finer.extend(arc(a,distance*i/8,curvature) for i in range(1,8))
            finer.append(b)
        poses,bounds = finer,np.repeat(bounds/8,8)


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


@lru_cache(maxsize=2)
def policy_class(path):
    path = policy_source(path)
    if path == policy_source():
        from cone_policy.policy import Policy
        return Policy
    sys.path.insert(0, str(path.parent))
    spec = importlib.util.spec_from_file_location('cone_policy.evaluated_cone_policy',path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module.Policy


@lru_cache(maxsize=1)
def survey():
    with gzip.open(HERE/'surveys.json.gz','rt',encoding='utf-8') as file:
        return json.load(file)['courses']['s']


def sample_summary(values):
    if not values:
        return None
    return {'samples':len(values),'mean_m':float(np.mean(values)),'median_m':float(np.median(values)),
            'min_m':float(min(values)),'max_m':float(max(values))}


def simulate(job):
    level, start, marked_side, mode, source, end_station = job
    cls = policy_class(source)
    policy = cls(speed_m_s=SPEED,adaptive=False,**({} if mode=='baseline' else {'offset_mode':mode}))
    course = survey()
    geometry = course['geometry']
    side = 1 if marked_side=='left' else -1
    reflect = np.array([1.,side])
    reference = Reference(np.asarray(geometry['paths']['remembered'])*reflect)
    finish = end_station if end_station is not None else reference.s[-1]-4.
    records = course['placements'][level]['cones']
    cones = np.array([c['xy'] for c in records])*reflect
    cone_tree = cKDTree(cones)
    # Reflection flips both sides together. Opposite-row membership is invariant.
    cone_rows = np.asarray([c['row'].startswith('left ') for c in records])
    wall = cones[cone_rows]
    if start=='cold':
        x,y,yaw = geometry['car']
        base = Pose(x,side*y,side*yaw)
    else:
        base = reference.start_pose(STARTS[start])
    previous, actuators = base, Actuators()
    station = maximum_station = STARTS[start]
    stop_age = 0.
    first_moving = None
    handover, last_steer = [], 0.
    first_stop_after_motion = None
    min_cone = min_sampled_cone = min_wall = min_inward_offset = math.inf
    tightest = None
    all_modes, core_sides, core_modes = Counter(), Counter(), Counter()
    realized_offset, selected_offset, held_width, offset_errors = [], [], [], []
    state_changes = []
    unsupported_core_bilateral = 0
    max_steer = total_travel = 0.
    outcome = 'time_limit'
    # Stops can rearm with repeated observations. Allow three seconds after
    # the plant actually comes to rest, plus ample headroom for slower progress.
    limit = math.ceil(((finish-station)/SPEED*2+15)/DT)
    for frame in range(limit):
        visible = observations(cones,base)
        decision = policy.step(ego_delta(previous,base),visible,DT)
        driving = decision['state']=='driving'
        path_mode = decision['path_mode'] if driving else 'stopped'
        all_modes[path_mode] += 1
        if not state_changes or state_changes[-1]['mode']!=path_mode:
            state_changes.append({'frame':frame,'station_m':round(station,3),'mode':path_mode,
                                  'reason':decision['reason']})
        if driving and first_moving is None:
            first_moving = frame
        if not driving and first_moving is not None and first_stop_after_motion is None:
            first_stop_after_motion = {'frame':frame,'station_m':float(station),'reason':decision['reason']}
        if CORE[0] <= station <= CORE[1]:
            core_modes[path_mode] += 1
            if driving and decision.get('boundary_side'):
                core_sides[decision['boundary_side']] += 1
                if decision.get('boundary_offset_m') is not None:
                    selected_offset.append(decision['boundary_offset_m'])
                if decision.get('remembered_width_m') is not None:
                    held_width.append(decision['remembered_width_m'])
        previous = base
        speed, steer = decision['speed_m_s'], decision['steering_rad']
        in_handover = 49.<=station<=64.
        bilateral = driving and bool(decision.get('gate_track_ids'))
        check_core = CORE[0]<=station<=CORE[1]
        grounded = (in_handover or check_core) and bilateral and verified_gates(decision,base,cone_tree,cone_rows)
        if check_core and bilateral and not grounded:
            unsupported_core_bilateral += 1
        change_deg = math.degrees(abs(steer-last_steer))
        last_steer = steer
        max_steer = max(max_steer,abs(steer))
        old_speed = actuators.speed_m_s
        base, actuators, poses, bounds = advance(base,actuators,speed,steer)
        centers,directions,gaps,bounds = clearance_samples(poses,bounds,cones)
        contact = np.flatnonzero(gaps<=0)
        if len(contact):
            end = int(contact[0])+1
            centers,directions,gaps,bounds = centers[:end],directions[:end],gaps[:end],bounds[:end-1]
        rear = centers - MID*directions
        total_travel += float(np.linalg.norm(np.diff(rear,axis=0),axis=1).sum())
        stations = reference.stations(rear)
        lower = swept_minimum(gaps,bounds)
        if in_handover:
            handover.append((station,grounded,change_deg,lower))
        if lower < min_cone:
            sample = 0
            if len(bounds):
                interval = int(np.argmin(np.minimum(gaps[:-1],gaps[1:])-bounds))
                sample = interval + int(gaps[interval+1] < gaps[interval])
            distances = rectangle_distance(body_coordinates(cones,centers[sample:sample+1],directions[sample:sample+1]))[0]
            nearest = int(np.argmin(distances))
            tightest = dict(station_m=float(stations[sample]),cone_index_zero_based=nearest,
                            physical_cone_xy=cones[nearest].tolist(),survey_row=records[nearest]['row'])
            min_cone = lower
        min_sampled_cone = min(min_sampled_cone,float(gaps.min()))
        crossing = None
        if np.any((stations>=24.) & (stations<=55.)):
            # Include complete physical row segments nearest to this frame.
            corner = np.clip(np.linalg.norm(wall-centers[0],axis=1).argmin(),0,len(wall)-1)
            local = wall[max(0,corner-12):min(len(wall),corner+13)]
            offsets, margins = wall_gaps(centers,directions,local,side)
            active = (stations>=24.) & (stations<=55.)
            min_inward_offset = min(min_inward_offset,float(offsets[active].min()))
            active_intervals = active[1:]|active[:-1]
            lowers = np.minimum(margins[:-1],margins[1:])-bounds
            min_wall = min(min_wall,float(lowers[active_intervals].min()) if active_intervals.any() else float(margins[active].min()))
            violated = np.where(active & (margins<=0))[0]
            crossing = int(violated[0]) if len(violated) else None
            if CORE[0]<=station<=CORE[1] and driving:
                realized_offset.append(float(offsets[0]))
                if decision.get('boundary_offset_m') is not None:
                    offset_errors.append(abs(offsets[0]-decision['boundary_offset_m']))
        hazards = [(int(contact[0]),'cone_contact')] if len(contact) else []
        if crossing is not None:
            hazards.append((crossing,'marked_row_crossing'))
        if hazards:
            substep,outcome = min(hazards)
            station = float(stations[substep])
            break
        station = float(stations[-1])
        maximum_station = max(maximum_station,station)
        if station>=finish:
            outcome = 'completed'
            break
        stop_age = stop_age+DT if not driving and max(old_speed,actuators.speed_m_s)<1e-5 else 0.
        if stop_age>=3.-1e-9:
            outcome = 'stopped'
            break
    rejoin = sustained_rejoin(handover)
    transition = [e for e in handover if 50.<=e[0]<=58.]
    first_grounded = next((e for e in handover if e[1]),None)
    correct_side = core_sides[marked_side]>0 and sum(core_sides.values())==core_sides[marked_side]
    finite = lambda x: float(x) if math.isfinite(x) else None
    return dict(placement=level,start=start,marked_side=marked_side,offset_mode=mode,outcome=outcome,
                clean_finish=(outcome=='completed' and min_cone>0 and min_wall>0 and rejoin is not None
                              and correct_side and not unsupported_core_bilateral),
                frames=frame+1,first_drive_frame=first_moving,first_stop_after_motion=first_stop_after_motion,
                start_station_m=STARTS[start],end_station_m=station,maximum_station_m=max(maximum_station,station),
                rear_axle_travel_m=total_travel,finish_gate_station_m=float(finish),
                reached_after_rejoin_gate=station>=AFTER_REJOIN,
                first_verified_bilateral_after_gap_station_m=rejoin['first_station_m'] if rejoin else None,
                verified_three_metre_bilateral_run=rejoin,
                handover=dict(first_grounded_bilateral_station_m=first_grounded[0] if first_grounded else None,
                              first_grounded_change_steering_deg=first_grounded[2] if first_grounded else None,
                              max_step_change_steering_deg_50_to_58m=max((e[2] for e in transition),default=None),
                              min_swept_cone_clearance_m_50_to_58m=min((e[3] for e in transition),default=None)),
                min_sampled_body_to_cone_flange_m=min_sampled_cone,
                min_swept_body_to_cone_flange_lower_bound_m=min_cone,tightest_approach=tightest,
                min_swept_body_to_marked_row_lower_bound_m=finite(min_wall),
                min_signed_inward_rear_offset_in_gap_m=finite(min_inward_offset),
                interior_offset_to_physical_row=sample_summary(realized_offset),
                interior_commanded_offset=sample_summary(selected_offset),
                interior_remembered_width=sample_summary(held_width),
                interior_absolute_offset_error=sample_summary(offset_errors),
                peak_abs_command_steering_deg=math.degrees(max_steer),mode_counts=dict(all_modes),
                interior_mode_counts=dict(core_modes),interior_inferred_side_counts=dict(core_sides),
                interior_unverified_bilateral_frames=unsupported_core_bilateral,correct_interior_side=correct_side,
                transitions=state_changes,
                last_decision={'state':decision['state'],'reason':decision['reason'],'detected_cones':len(visible),
                               'tracks':len(decision['tracks']),'boundary_source':decision.get('boundary_source'),
                               'capture_body_xy_yaw':[previous.x,previous.y,previous.yaw],
                               'visible_cones_xy_base_m':visible.round(4).tolist()})


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--levels',nargs='+',choices=('clean','regular','stress'),default=('clean','regular','stress'))
    p.add_argument('--starts',nargs='+',choices=tuple(STARTS),default=('cold','approach','wide_approach','entry'))
    p.add_argument('--sides',nargs='+',choices=('left','right'),default=('left','right'))
    p.add_argument('--modes',nargs='+',choices=('baseline','fixed','remembered'),default=('fixed','remembered'))
    p.add_argument('--policy-file',type=Path,default=policy_source())
    p.add_argument('--end-station',type=float,help='forward rear-axle station gate (default 4 m before the survey end)')
    p.add_argument('--jobs',type=int,default=1)
    p.add_argument('--output',type=Path,help='write metrics and transitions to this JSON file')
    args=p.parse_args()
    if args.jobs<1 or (args.end_station is not None and not max(STARTS[s] for s in args.starts)<args.end_station<=89.25):
        p.error('choose positive jobs and an end station ahead of the starts, within the 89.25 m course')
    source=policy_source(args.policy_file)
    initial_hash=digest(source)
    jobs=list(product(args.levels,args.starts,args.sides,args.modes,[str(source)],[args.end_station]))
    if args.jobs==1:
        rows=list(map(simulate,jobs))
    else:
        with ProcessPoolExecutor(max_workers=args.jobs) as pool:
            rows=list(pool.map(simulate,jobs))
    for r in rows:
        print(f'{r["placement"]:<7} {r["start"]:<8} {r["marked_side"]:<5} {r["offset_mode"]:<10} '
              f'{r["outcome"]:<20} station {r["end_station_m"]:.2f} m; '
              f'swept clearance >= {r["min_swept_body_to_cone_flange_lower_bound_m"]:.3f} m')
    if digest(source)!=initial_hash:
        raise RuntimeError('Policy source changed during scoring. Repeat the run against one revision.')
    if args.output:
        output=dict(policy_sha256=digest(source),plant_sha256=digest(AUTONOMY/'plant.py'),
                    survey_sha256=digest(HERE/'surveys.json.gz'),runner_sha256=digest(Path(__file__)),
                    settings=dict(control_hz=1./DT,plant='limited',plant_substeps_per_second=SUBSTEPS_PER_S,
                                  speed_m_s=SPEED,adaptive=False,forward_fan_half_angle_deg=45.,
                                  observation_x_min_m=.25,observation_x_max_m=4.,control_delay_s=0.,
                                  cone_flange_radius_m=FLANGE,body_length_m=2*HALF_LENGTH,body_width_m=2*HALF_WIDTH,
                                  rear_to_body_midpoint_m=MID,minimum_stationary_stop_duration_s=3.,
                                  offset_scoring_station_range_m=CORE,one_row_station_range_m=[24.,55.],
                                  observations='Exact anonymous cone centers sorted by measured range and exact relative body motion. No images, occlusion or detector.',
                                  right_hand_variant='Reflection of the entire S course and spawn through the world X axis.',
                                  minimum_clearance='Full body against physical cone disks at plant endpoints with a swept bound. Inconclusive intervals use up to 64 times finer spacing on the exact same subarcs.',
                                  verified_rejoin='All selected gate track positions match physical cone centers within 0.1 mm, with opposite true rows for every gate, continuously for at least 3 m after station 55.',
                                  offset_measurement='Signed perpendicular rear-axle distance to the realized piecewise-linear marked row.',
                                  progress='Rear axle projected onto the nominal centerline. Finish gate is four metres before the open survey end by default.'),
                    trials=rows)
        args.output.write_text(json.dumps(output,indent=2,allow_nan=False)+'\n')


if __name__=='__main__':
    main()
