# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Ego-frame cone mapping, Delaunay gate traversal and Ackermann pure pursuit.

Input axes are base_link (+X forward, +Y left, +yaw counterclockwise). No
track side, survey, global pose or absolute odometry is needed.
"""
from collections import defaultdict
from dataclasses import dataclass
import math

import numpy as np
from scipy.optimize import linear_sum_assignment
from scipy.spatial import Delaunay, QhullError


WIDTH = 1.2
WHEELBASE = .32
REAR_X = -WHEELBASE/2
LOOKAHEAD = 1.
SPEED = .5
MAX_STEERING = .45
HORIZON = 4.
MIN_CONE_CLEARANCE = .20  # 145 mm vehicle half-width + 42.5 mm flange + 12.5 mm margin
EUCLIDEAN_GATE = .30
CHI2_GATE = 9.21034  # 99th percentile for two coordinates


def rotation(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s], [s, c]])


def predict(point, covariance, delta, delta_cov):
    """Inverse ego motion. Delta covariance is (dx,dy,dyaw) in the prior base."""
    r = rotation(-delta[2])
    updated = r @ (point - delta[:2])
    g = np.column_stack((-r, [updated[1], -updated[0]]))
    return updated, r @ covariance @ r.T + g @ delta_cov @ g.T


def associate(tracks, observations):
    """Maximum-cardinality gated assignment, then minimum total squared Mahalanobis distance."""
    if not tracks or not observations:
        return []
    measurements = np.asarray([z for z, _ in observations])
    noises = np.asarray([r for _, r in observations])
    n, m = len(tracks), len(observations)
    # A dummy column per track lets it remain unmatched. Missing one permitted
    # pair costs more than the largest possible difference between full matches.
    miss = (min(m,n)+1)*CHI2_GATE
    costs = np.full((n, m+n), miss)
    for i, (mean, p) in enumerate(tracks):
        d = measurements-mean
        innovation = p+noises
        solved = np.linalg.solve(innovation, d[...,None])[...,0]
        distance = np.einsum("ij,ij->i", d, solved)
        allowed = (np.einsum("ij,ij->i",d,d) <= EUCLIDEAN_GATE**2) & (distance <= CHI2_GATE)
        costs[i,:m] = np.where(allowed, distance, miss*2)
    rows, cols = linear_sum_assignment(costs)
    return [(int(i),int(j)) for i,j in zip(rows,cols) if j<m and costs[i,j] < miss]


def delaunay(points):
    if len(points)<3:
        return []
    try:
        return [tuple(map(int,t)) for t in Delaunay(points).simplices]
    except QhullError:
        return []


@dataclass
class Track:
    id: int
    mean: np.ndarray
    covariance: np.ndarray
    hits: int = 1
    unseen: float = 0.


def observation_noise(x, y):
    # Cone estimates summarize a central depth ROI. Range noise grows with
    # distance; rotation uncertainty enters separately through the VO Jacobian.
    return np.diag([(.025+.012*math.hypot(x,y))**2, (.020+.007*math.hypot(x,y))**2])


def angle_error(a, b):
    return abs(math.remainder(a-b, 2*math.pi))


@dataclass
class Gate:
    midpoint: np.ndarray
    edge: np.ndarray
    width: float
    track_ids: tuple


def triangulate(tracks):
    gates = {}
    neighbours = defaultdict(list)
    points = np.array([t.mean for t in tracks])
    triangles = delaunay(points)
    for i, (a,b,c) in enumerate(triangles):
        edges = []
        for u,v in ((a,b),(b,c),(c,a)):
            key = tuple(sorted((u,v)))
            if key not in gates:
                edge = points[v]-points[u]
                width = math.hypot(*edge)
                if not .70*WIDTH <= width <= 1.48*WIDTH:
                    continue
                midpoint = (points[u]+points[v])/2
                gates[key] = Gate(midpoint,edge,width,(tracks[u].id,tracks[v].id))
            edges.append(key)
        for key in edges:
            neighbours[key].extend((i,other) for other in edges if other != key)
    return gates, neighbours, len(triangles)


def gate_error(gate, heading):
    # The measured width is the perpendicular distance between the boundary
    # points. The full Delaunay edge can be longer on staggered rows.
    c, s = math.cos(heading), math.sin(heading)
    width = abs(c*gate.edge[1]-s*gate.edge[0])
    return abs(width-WIDTH)


def clear_segment(start, end, positions):
    segment = end-start
    fraction = np.clip(((positions-start) @ segment) / (segment@segment), 0., 1.)
    offset = positions-start-fraction[:,None]*segment
    return bool(np.all(np.einsum("ij,ij->i",offset,offset) >= MIN_CONE_CLEARANCE**2))


def select_path(tracks, previous, lookahead=LOOKAHEAD):
    """Enumerate finite, forward, simple gate paths across adjacent triangles.

    An entry and exit edge share a triangle. Re-entering that triangle or a
    visited gate is disallowed. Width, mid-point spacing, turn angle and hull
    constraints reject longitudinal edges and isolated end-of-course guesses.
    """
    rear = np.array([REAR_X, 0.])
    gates, adjacent, n_triangles = triangulate(tracks)
    positions = np.asarray([t.mean for t in tracks])
    roots = []
    for key, gate in gates.items():
        dx,dy = gate.midpoint-rear
        if .055 < dx <= 2.5 and abs(dy) <= .25+.20*dx and gate_error(gate,0.) < .31*WIDTH:
            roots.append((math.hypot(dx,dy),key))
    info = dict(triangles=n_triangles, candidate_gates=len(gates), candidate_paths=0)
    if not roots:
        return [], [], info
    roots.sort()
    group_end = roots[0][0]+.38
    fallback = False
    best_score, best_ids = -math.inf, ()
    for distance, start in roots:
        if distance > group_end:
            if best_ids:
                break
            # A dead-end near gate cannot veto the next independently supported
            # series. A new entry beyond the failed roots must clear known cones.
            fallback, group_end = True, distance+.38
        root = gates[start]
        if fallback and not clear_segment(rear,root.midpoint,positions):
            continue
        initial_heading = math.atan2(root.midpoint[1],root.midpoint[0]-REAR_X)
        stack = [((start,), frozenset(), initial_heading, distance, abs(root.midpoint[1])*1.8)]
        while stack:
            ids, triangles, heading, length, penalty = stack.pop()
            here = gates[ids[-1]].midpoint
            if len(ids) >= 3 and length-distance >= .37 and math.dist(here,rear) >= lookahead:
                # Prefixes remain candidates when a further branch is implausible.
                info["candidate_paths"] += 1
                score = length + .025*len(ids) - penalty
                if score > best_score:
                    best_score, best_ids = score, ids
            if length >= HORIZON:
                continue
            for triangle, target in adjacent[ids[-1]]:
                if triangle in triangles or target in ids:
                    continue
                gate = gates[target]
                dx,dy = gate.midpoint-here
                step = math.hypot(dx,dy)
                next_heading = math.atan2(dy,dx)
                bend = angle_error(heading,next_heading)
                width_error = gate_error(gate,next_heading)
                if (not .07 <= step <= .92 or abs(next_heading) > 1.32 or
                    bend > .55+.50*step or width_error > .31*WIDTH):
                    continue
                continuity = 0.
                if len(previous)>1:
                    # Distance from this midpoint to the previous chosen polyline.
                    a, b = previous[:-1], previous[1:]
                    ab = b-a
                    fractions = np.clip(np.sum((gate.midpoint-a)*ab,axis=1)/
                                        np.maximum(np.sum(ab*ab,axis=1),1e-10),0.,1.)
                    continuity = min(.45, float(np.min(np.linalg.norm(a+fractions[:,None]*ab-gate.midpoint,axis=1))))
                cost = .45*bend*bend + .35*width_error + .20*step*continuity
                stack.append((ids+(target,),triangles|{triangle},next_heading,length+step,penalty+cost))
    if not best_ids:
        return [], [], info
    return [rear.tolist()]+[gates[k].midpoint.tolist() for k in best_ids], [gates[k].track_ids for k in best_ids], info


def pursuit(path, lookahead=LOOKAHEAD):
    """First forward intersection of the path with the rear-axle lookahead circle."""
    rear = np.asarray([REAR_X,0.])
    for start, end in zip(path, path[1:]):
        a = np.asarray(start)-rear
        d = np.asarray(end)-np.asarray(start)
        aa = d@d
        b = a@d
        disc = b*b-aa*(a@a-lookahead**2)
        if aa <= 1e-10 or disc < 0:
            continue
        t = (-b+math.sqrt(disc))/aa
        if 0 <= t <= 1:
            target = a+t*d
            if target[0] > .1:
                steering = math.atan(2*WHEELBASE*target[1]/lookahead**2)
                return float(np.clip(steering,-MAX_STEERING,MAX_STEERING)), (rear+target).tolist()
    return 0., None


def path_preview(path):
    """Arc length and maximum unsigned circle curvature, sampled over the next 3 m."""
    vertices = np.asarray(path,dtype=float)
    stations = np.r_[0., np.cumsum(np.linalg.norm(np.diff(vertices,axis=0),axis=1))]
    length = float(stations[-1])
    distance = min(3.,length)
    intervals = max(2,math.floor(distance/.50))
    query = np.linspace(0.,distance,intervals+1)
    sampled = np.column_stack([np.interp(query,stations,vertices[:,i]) for i in range(2)])
    a,b = np.diff(sampled,axis=0)[:-1],np.diff(sampled,axis=0)[1:]
    cross = a[:,0]*b[:,1]-a[:,1]*b[:,0]
    denominator = np.linalg.norm(a,axis=1)*np.linalg.norm(b,axis=1)*np.linalg.norm(a+b,axis=1)
    curvature = np.divide(2.*np.abs(cross),denominator,out=np.zeros_like(cross),where=denominator>1e-12)
    return length,float(np.max(curvature))


# A 180-degree corner can hide its entire inner row. Ten lane widths bound
# the continued distance even if fresh outer cones remain in view.
SINGLE_MAX_TRAVEL = 10*WIDTH
SINGLE_MAX_TIME = 30.
STRAIGHT_TRANSITION = WIDTH


def gate_sides(path, gates, tracks):
    """Recover geometric left/right from actual gates and the chosen travel direction."""
    positions = {t.id:t.mean for t in tracks}
    sides = {}
    for i,(u,v) in enumerate(gates,1):
        tangent = np.subtract(path[min(i+1,len(path)-1)],path[i-1])
        edge = positions[u]-positions[v]
        side = 1 if tangent[0]*edge[1]-tangent[1]*edge[0]>0 else -1
        sides[u],sides[v] = side,-side
    return sides


def offset_centers(points, side):
    """Half-width normal offset; tangent angles at vertices bisect the two adjacent chords."""
    steps = np.diff(points,axis=0)
    chords = np.unwrap(np.arctan2(steps[:,1],steps[:,0]))
    bends = np.diff(chords)
    # Extrapolate the half chord turn at each end of the observed polyline.
    tangents = np.r_[chords[0]-bends[0]/2, chords[:-1]+bends/2, chords[-1]+bends[-1]/2]
    normals = np.column_stack((-np.sin(tangents),np.cos(tangents)))
    return points - side*WIDTH/2*normals, chords


def single_boundary(tracks, sides, carry_side=None, lookahead=LOOKAHEAD):
    """Continue a known outer boundary using a forward chain of measured landmarks.

    At least one real boundary ID must carry side evidence from the preceding
    corridor. Extend that chain via width-independent longitudinal gaps and
    smooth headings. Reject competing explanations with different steering.
    """
    ordered = sorted((t for t in tracks if -.65 <= t.mean[0] <= 3.8 and abs(t.mean[1]) < 2.6),
                     key=lambda t:t.mean[0])
    candidates = []
    for start,t in enumerate(ordered):
        if t.id not in sides or t.mean[0] > 1.55:
            continue
        side = sides[t.id]
        stack = [([start],None)]
        while stack:
            indices,heading = stack.pop()
            last = ordered[indices[-1]]
            if len(indices)>=3:
                chain = [ordered[i] for i in indices]
                fresh = sum(q.unseen <= .36 and q.hits >= 2 for q in chain)
                if fresh>=2:
                    positions = np.array([q.mean for q in chain])
                    centers,chords = offset_centers(positions,side)
                    # An outer bend curves inward. The initial chords may enter
                    # a straight or reverse bend near the far end of the chain.
                    turns = -side*(chords[1:]-chords[0])
                    curved = max(turns) >= .10
                    path = [[REAR_X,0.]]+[c.tolist() for c in centers if c[0]>REAR_X+.04]
                    steer,target = pursuit(path,lookahead)
                    if ((curved or side==carry_side) and target and len(path)>=3 and path[1][0] <= 1.55 and
                        abs(path[1][1]) < .30+.20*(path[1][0]-REAR_X) and
                        all(b[0]>a[0] for a,b in zip(path,path[1:]))):
                        score = min(3.5,path[-1][0])+ .10*len(chain)-.55*math.hypot(path[1][0]-REAR_X,path[1][1])
                        candidates.append((score,side,chain,centers,path,steer,curved))
            for j in range(indices[-1]+1,len(ordered)):
                nxt = ordered[j]
                dx,dy = nxt.mean-last.mean
                if dx > 1.15:
                    break
                distance = math.hypot(dx,dy)
                angle = math.atan2(dy,dx)
                if (not .34<=distance<=1.15 or abs(angle)>1.38 or
                    (heading is not None and angle_error(angle,heading)>.56) or
                    sides.get(nxt.id,side)!=side):
                    continue
                stack.append((indices+[j],angle))
    if not candidates:
        return None
    candidates.sort(key=lambda c:c[0],reverse=True)
    best = candidates[0]
    # A second outer-side hypothesis, or two equally supported chains that
    # disagree materially at the pursuit target, require new observations.
    if any(other[1]!=best[1] or (other[0]>best[0]-.35 and abs(other[5]-best[5])>.10)
           for other in candidates[1:]):
        return None
    _,side,chain,centers,path,_,curved=best
    return dict(path=path,boundary_side="left" if side>0 else "right",boundary_track_ids=[t.id for t in chain],
                outer_curve_observed=bool(curved),inferred_centers=centers.tolist(),side_anchor_ids=[t.id for t in chain if sides.get(t.id)==side])


class Policy:
    def __init__(self, speed_m_s=SPEED, adaptive=False):
        if not math.isfinite(speed_m_s) or not 0 < speed_m_s <= 10.:
            raise ValueError("cruise speed must be in (0, 10] m/s")
        self.speed_m_s = float(speed_m_s)
        self.adaptive = bool(adaptive)
        self.tracks = []
        self.next_id = 1
        self.previous_path = np.empty((0,2))
        self.time_since_observation = math.inf
        self.sides = {}
        self.since_bilateral_s = self.since_bilateral_m = math.inf
        self.curve_side = None
        self.since_curve_m = self.since_curve_s = math.inf

    def step(self, delta, observations, dt=.1, delta_cov=None, *, uncompensated_speed_m_s=None,
             tracking_only=False):
        """Update once per stereo/VO capture. delta=None denotes lost relative pose.

        Observations are a sequence of detected ground-plane (x,y) positions
        in this capture's base. Output speed and front road-wheel angle are in
        m/s and radians. The returned path and track covariances share that base.
        A manual display may request tracking_only to finish after the Kalman update.
        """
        reply = dict(speed_m_s=0., steering_rad=0., state="stopped", reason="", tracks=[], path=[],
                     adaptive=self.adaptive, cruise_speed_m_s=self.speed_m_s, lookahead_m=LOOKAHEAD,
                     preview_curvature_per_m=None, vo_speed_m_s=None, control_dt_s=dt,
                     path_length_m=None, pursuit_curvature_per_m=None, curve_speed_limit_m_s=None,
                     horizon_speed_limit_m_s=None, accel_speed_limit_m_s=None,
                     gate_track_ids=[], path_mode="none", candidate_paths=0, candidate_gates=0, triangles=0, target=None,
                     matched_observations=0, new_tracks=0, accepted_observations=0)
        d = np.asarray(delta,dtype=float)
        uncompensated = uncompensated_speed_m_s is not None
        reply.update(ego_compensation=not uncompensated, speed_reference_m_s=None)
        if uncompensated:
            if delta is not None or not math.isfinite(uncompensated_speed_m_s) or not 0 <= uncompensated_speed_m_s <= 10:
                raise ValueError("uncompensated mode requires no ego delta and a valid previous command")
            d = np.zeros(3)
        if (d.shape != (3,) or not np.all(np.isfinite(d)) or not 0 < dt <= 1 or
            math.hypot(*d[:2]) > .50 or abs(d[2]) > .65):
            self.curve_side = None
            self.since_curve_m = self.since_curve_s = math.inf
            self.tracks.clear()
            self.sides.clear()
            self.since_bilateral_s = self.since_bilateral_m = math.inf
            self.previous_path = np.empty((0,2))
            self.time_since_observation = math.inf
            reply["reason"] = "missing_or_discontinuous_vo"
            return reply
        if delta_cov is None:
            length = math.hypot(*d[:2])
            q = np.diag([(.002+.045*length)**2, (.002+.035*length)**2,
                         (.0015+.035*abs(d[2])+.015*length)**2])
        else:
            q = np.asarray(delta_cov,dtype=float)
            if (q.shape != (3,3) or not np.all(np.isfinite(q)) or
                not np.allclose(q,q.T,atol=1e-9) or np.linalg.eigvalsh(q).min() < -1e-9 or
                np.any(np.diag(q) > [.25**2,.25**2,.18**2])):
                return self.step(None, [], dt)
        # VO reports the base midpoint. Move that displacement to the rear
        # axle, where bicycle-model speed and pure-pursuit curvature are defined.
        rear_dx = d[0]+REAR_X*(math.cos(d[2])-1.)
        rear_dy = d[1]+REAR_X*math.sin(d[2])
        speed = uncompensated_speed_m_s if uncompensated else math.hypot(rear_dx,rear_dy)/dt
        lookahead = min(1.60,max(.75,.75+.38*speed)) if self.adaptive else LOOKAHEAD
        reply.update(lookahead_m=lookahead,vo_speed_m_s=None if uncompensated else speed, speed_reference_m_s=speed)
        for t in self.tracks:
            t.mean, t.covariance = predict(t.mean,t.covariance,d,q)
            t.unseen += dt
        prior = (self.previous_path-d[:2]) @ rotation(-d[2]).T
        obs = []
        for point in observations:
            z = np.asarray(point,dtype=float)
            if z.shape != (2,) or not np.all(np.isfinite(z)) or not -.2 <= z[0] <= 7. or abs(z[1]) > 4.:
                continue
            if any(np.linalg.norm(z-previous)<.085 for previous,_ in obs):
                continue
            obs.append((z,observation_noise(*z)))
        pairs = associate([(t.mean,t.covariance) for t in self.tracks],obs)
        for i,j in pairs:
            t = self.tracks[i]
            z,r = obs[j]
            gain = np.linalg.solve(t.covariance+r,t.covariance.T).T
            t.mean = t.mean+gain@(z-t.mean)
            # Joseph form maintains symmetry and positive semidefiniteness.
            residual = np.eye(2)-gain
            t.covariance = residual @ t.covariance @ residual.T + gain @ r @ gain.T
            t.hits += 1
            t.unseen = 0.
        used = {j for _,j in pairs}
        for j,(z,r) in enumerate(obs):
            if j not in used:
                self.tracks.append(Track(self.next_id,z.copy(),r.copy()))
                self.next_id += 1
        self.tracks = [t for t in self.tracks if t.unseen <= (3.2 if t.hits>=2 else .45) and
                       -.75 <= t.mean[0] <= 7. and abs(t.mean[1]) <= 4. and
                       np.linalg.eigvalsh(t.covariance).max() <= .25**2]
        self.time_since_observation = 0. if obs else self.time_since_observation+dt
        reply.update(matched_observations=len(pairs),new_tracks=len(obs)-len(pairs),accepted_observations=len(obs),
                     tracks=[dict(id=t.id,xy=t.mean.tolist(),covariance=t.covariance.tolist(),hits=t.hits,
                                  unseen_s=t.unseen) for t in self.tracks])
        if tracking_only:
            return reply
        self.since_bilateral_s += dt
        travel = speed*dt if uncompensated else math.hypot(*d[:2])
        self.since_bilateral_m += travel
        self.since_curve_s += dt
        self.since_curve_m += travel
        if self.time_since_observation > .45:
            self.previous_path = np.empty((0,2))
            reply["reason"] = "no_recent_cone_observations"
            return reply
        active_ids = {t.id for t in self.tracks}
        self.sides = {i:s for i,s in self.sides.items() if i in active_ids}
        local = [t for t in self.tracks if -.75<t.mean[0] < HORIZON+.85 and abs(t.mean[1])<3.]
        path, gates, info = select_path(local,prior,lookahead)
        reply.update(info, path=path, gate_track_ids=gates)
        steer, target = pursuit(path,lookahead)
        if target is not None:
            reply["path_mode"] = "bilateral_delaunay"
            self.sides.update(gate_sides(path,gates,local))
            self.since_bilateral_s = self.since_bilateral_m = 0.
            self.curve_side = None
            self.since_curve_m = self.since_curve_s = math.inf
        elif (self.sides and self.since_bilateral_s <= SINGLE_MAX_TIME and self.since_bilateral_m <= SINGLE_MAX_TRAVEL):
            carry_side = self.curve_side if self.since_curve_m <= STRAIGHT_TRANSITION and self.since_curve_s <= 3. else None
            continuation = single_boundary(local,self.sides,carry_side,lookahead)
            if continuation:
                path = continuation["path"]
                steer,target = pursuit(path,lookahead)
                side = 1 if continuation["boundary_side"]=="left" else -1
                self.sides.update({i:side for i in continuation["boundary_track_ids"]})
                if continuation["outer_curve_observed"]:
                    self.curve_side = side
                    self.since_curve_m = self.since_curve_s = 0.
                reply.update(continuation,path_mode="single_boundary",since_bilateral_s=self.since_bilateral_s,
                             since_bilateral_m=self.since_bilateral_m,since_curve_m=self.since_curve_m,
                             since_curve_s=self.since_curve_s)
        if target is None:
            self.previous_path = np.empty((0,2))
            reply["reason"] = "insufficient_forward_corridor"
            return reply
        self.previous_path = np.asarray(path)
        length, preview_curvature = path_preview(path)
        pursuit_curvature = 2.*target[1]/lookahead**2
        command_speed = self.speed_m_s
        if self.adaptive:
            curvature = max(preview_curvature,abs(pursuit_curvature),.001)
            curve_limit = math.sqrt(1.0/curvature)
            horizon_limit = math.sqrt(2.*1.6*max(.05,length-.55))
            accel_limit = speed+1.5*dt
            command_speed = min(command_speed,curve_limit,horizon_limit,accel_limit)
            reply.update(curve_speed_limit_m_s=curve_limit,horizon_speed_limit_m_s=horizon_limit,
                         accel_speed_limit_m_s=accel_limit)
        reply.update(speed_m_s=command_speed,steering_rad=steer,target=target,state="driving",
                     path_length_m=length,preview_curvature_per_m=preview_curvature,
                     pursuit_curvature_per_m=pursuit_curvature,
                     reason="supported_gate_path" if reply["path_mode"]=="bilateral_delaunay" else "tracked_outer_boundary")
        return reply
