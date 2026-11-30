# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Independently verify a logged cone-centerline command, using the Python standard library."""
from bisect import bisect_left
import math


TOL = 1e-6
REAR_X = -.160
WHEELBASE = .320
LOOKAHEAD = 1.0
CRUISE = .5
MAX_STEERING = .45


def scalar(x):
    return type(x) in (float,int) and math.isfinite(x)


def point(value):
    return isinstance(value,(list,tuple)) and len(value)==2 and all(map(scalar,value))


def close(a,b):
    return abs(a-b) <= TOL


def track_positions(tracks):
    positions = {}
    for tr in tracks:
        i, xy, p = tr["id"], tr["xy"], tr["covariance"]
        if type(i) is not int or i < 1 or i in positions or not point(xy):
            raise ValueError("invalid track identity or position")
        if len(p)!=2 or not all(map(point,p)) or abs(p[0][1]-p[1][0]) > 1e-9:
            raise ValueError("invalid track covariance")
        # Small eigenvalue of a symmetric 2x2 covariance. Use a tight numerical
        # tolerance in square metres, independent of the coordinate comparison.
        low = (p[0][0]+p[1][1] - math.hypot(p[0][0]-p[1][1],2*p[0][1]))/2
        if low < -1e-10:
            raise ValueError("indefinite track covariance")
        positions[i] = xy
    return positions


def path_supported(path, gates, positions):
    if not path:
        return not gates
    if len(path) != len(gates)+1 or not all(map(point,path)) or math.dist(path[0],(REAR_X,0.)) > TOL:
        return False
    previous, visited = set(), set()
    for gate, midpoint in zip(gates,path[1:]):
        if len(gate)!=2 or any(type(i) is not int or i not in positions for i in gate):
            return False
        endpoints = frozenset(gate)
        if len(endpoints)!=2 or endpoints in visited or (previous and len(endpoints & previous)!=1):
            return False
        a,b = (positions[i] for i in gate)
        expected = [(u+v)/2 for u,v in zip(a,b)]
        if math.dist(expected,midpoint)>TOL:
            return False
        previous = endpoints
        visited.add(endpoints)
    return True


def boundary_supported(p, positions):
    ids = p["boundary_track_ids"]
    if (p["boundary_side"] not in ("left","right") or len(ids)<3 or len(set(ids))!=len(ids) or
        any(i not in positions for i in ids) or not p["side_anchor_ids"] or
        any(i not in ids for i in p["side_anchor_ids"]) or p["gate_track_ids"]):
        return False
    side = 1 if p["boundary_side"]=="left" else -1
    points = [positions[i] for i in ids]
    fresh = {t["id"] for t in p["tracks"] if t["unseen_s"] <= .36 and t["hits"] >= 2}
    if len(fresh.intersection(ids))<2:
        return False
    chords = []
    for a,b in zip(points,points[1:]):
        heading = math.atan2(b[1]-a[1], b[0]-a[0])
        if not .34-TOL<=math.dist(a,b)<=1.15+TOL or abs(heading)>1.38+TOL:
            return False
        if chords and abs(heading-chords[-1])>.56+TOL:
            return False
        chords.append(heading)
    bend_seen = max(-side*(c-chords[0]) for c in chords[1:]) >= .10
    if p.get("outer_curve_observed",bend_seen) != bend_seen:
        return False
    if not bend_seen and (not 0<=p["since_curve_m"]<=1.2+TOL or not 0<=p["since_curve_s"]<=3.+TOL):
        return False
    if not 0<=p["since_bilateral_m"]<=12.+TOL or not 0<=p["since_bilateral_s"]<=30.+TOL:
        return False
    normals = [(3*chords[0]-chords[1])/2]+[(a+b)/2 for a,b in zip(chords,chords[1:])]+[(3*chords[-1]-chords[-2])/2]
    inferred = [(x+side*.60*math.sin(h),y-side*.60*math.cos(h)) for (x,y),h in zip(points,normals)]
    expected = [(REAR_X,0.)]+[c for c in inferred if c[0]>REAR_X+.04]
    return (len(expected)==len(p["path"]) and len(inferred)==len(p["inferred_centers"]) and
            all(point(v) and math.dist(v,c)<=TOL for v,c in zip(p["path"],expected)) and
            all(point(v) and math.dist(v,c)<=TOL for v,c in zip(p["inferred_centers"],inferred)))


def validate_boundary_history(rows, odometry_mode="vo"):
    """Trace each one-sided anchor back to a real measured gate in preceding captures."""
    labels = {}
    last_pair_s = last_pair_distance = None
    last_curve_side = last_curve_s = last_curve_distance = None
    travel = 0.
    try:
        for index, row in enumerate(rows):
            p, vo = row["policy"], row["vo"]
            if odometry_mode == "off":
                # Time/distance budgets may use the issued command. The mapped
                # track coordinates receive no predicted translation or rotation.
                if p.get("reason") == "missing_or_discontinuous_vo":
                    return False
                if index:
                    travel += rows[index-1]["command"]["speed_m_s"] * p["control_dt_s"]
            else:
                if not vo["valid"] or p.get("reason")=="missing_or_discontinuous_vo":
                    labels.clear()
                    last_pair_s = last_curve_side = None
                    continue
                travel += math.hypot(*vo["delta"][:2])
            now = row["simulation_time_s"]
            pos = {t["id"]:t["xy"] for t in p["tracks"]}
            labels = {i:s for i,s in labels.items() if i in pos}
            if p["state"] != "driving":
                continue
            if p.get("path_mode","bilateral_delaunay")=="bilateral_delaunay":
                path = p["path"]
                for k,(u,v) in enumerate(p["gate_track_ids"],1):
                    start,end = path[k-1],path[min(k+1,len(path)-1)]
                    cross = ((end[0]-start[0])*(pos[u][1]-pos[v][1])-
                             (end[1]-start[1])*(pos[u][0]-pos[v][0]))
                    labels[u],labels[v] = (("left","right") if cross>0 else ("right","left"))
                last_pair_s,last_pair_distance = now,travel
                last_curve_side = None
            else:
                side, ids = p["boundary_side"],p["boundary_track_ids"]
                if (last_pair_s is None or not close(p["since_bilateral_s"],now-last_pair_s) or
                    not close(p["since_bilateral_m"],travel-last_pair_distance) or not p["side_anchor_ids"] or
                    p["side_anchor_ids"] != [i for i in ids if labels.get(i)==side] or
                    any(labels.get(i,side)!=side for i in ids)):
                    return False
                if p.get("outer_curve_observed",True):
                    last_curve_side,last_curve_s,last_curve_distance=side,now,travel
                elif (last_curve_side!=side or not close(p["since_curve_s"],now-last_curve_s) or
                      not close(p["since_curve_m"],travel-last_curve_distance)):
                    return False
                labels.update({i:side for i in ids})
        return True
    except (KeyError,TypeError,ValueError,IndexError,OverflowError,ZeroDivisionError):
        return False


def forward_target(path, lookahead=LOOKAHEAD):
    """Locate the first outward circle crossing by bisection, separate from the controller formula."""
    rear = (REAR_X,0.)
    for a,b in zip(path,path[1:]):
        if math.dist(a,rear)>lookahead+1e-10 or math.dist(b,rear)<lookahead-1e-10:
            continue
        lo,hi = 0.,1.
        for _ in range(48):
            t = (lo+hi)/2
            xy = (a[0]+t*(b[0]-a[0]), a[1]+t*(b[1]-a[1]))
            if math.dist(xy,rear) >= lookahead:
                hi = t
            else:
                lo = t
        target = (a[0]+hi*(b[0]-a[0]), a[1]+hi*(b[1]-a[1]))
        if target[0] > REAR_X+.1:
            return target
    return None


def preview(path):
    """Resample independent equal-arc path stations and measure circumscribed curvature."""
    lengths = [0.]
    for a,b in zip(path,path[1:]):
        lengths.append(lengths[-1]+math.dist(a,b))
    horizon = min(3., lengths[-1])
    n = max(2, int(horizon/.50))
    points = [path[0]]
    for i in range(1,n+1):
        distance = horizon*i/n
        k = min(len(path)-1, max(1, bisect_left(lengths,distance)))
        fraction = (distance-lengths[k-1])/(lengths[k]-lengths[k-1])
        points.append([a+fraction*(b-a) for a,b in zip(path[k-1],path[k])])
    peak = 0.
    for a,b,c in zip(points,points[1:],points[2:]):
        denom = math.dist(a,b)*math.dist(b,c)*math.dist(a,c)
        if denom > 1e-12:
            area2 = (b[0]-a[0])*(c[1]-b[1])-(b[1]-a[1])*(c[0]-b[0])
            peak = max(peak,2*abs(area2)/denom)
    return lengths[-1],peak


def validate_decision(row, cruise_speed=CRUISE, adaptive=False, dt=None, odometry_mode="vo", previous_issued_speed=0.):
    """Check logged marginal KFs, consecutive gate support, pursuit, and actuator interlock."""
    try:
        cmd, p = row["command"], row["policy"]
        values = [cmd["speed_m_s"],cmd["steering_rad"],p["speed_m_s"],p["steering_rad"]]
        fresh = row.get("input_fresh", row["detector_matched"])
        if (not all(map(scalar,values)) or type(row["vo"]["valid"]) is not bool or
            type(row["detector_matched"]) is not bool or type(fresh) is not bool):
            return False
        speed, steer, intended_speed, intended_steer = values
        positions = track_positions(p["tracks"])
        lookahead = LOOKAHEAD
        if "adaptive" in p or adaptive or cruise_speed != CRUISE:
            if p["adaptive"] is not adaptive or not close(p["cruise_speed_m_s"],cruise_speed):
                return False
            if dt is not None and (adaptive or "control_dt_s" in p) and not close(p["control_dt_s"],dt):
                return False
        reference = None
        if odometry_mode == "off":
            motion = row["vo"]
            if (motion["valid"] or motion["delta"] is not None or motion["backend"]!="disabled"
                    or p["ego_compensation"] is not False or p["vo_speed_m_s"] is not None
                    or not close(p["speed_reference_m_s"],previous_issued_speed)):
                return False
            reference = previous_issued_speed
            if adaptive:
                lookahead = min(1.60,max(.75,.75+.38*reference))
        else:
            if p.get("ego_compensation",True) is not True:
                return False
            if adaptive or "speed_reference_m_s" in p:
                delta = row["vo"].get("delta") or []
                continuous = (row["vo"]["valid"] and len(delta)==3 and all(map(scalar,delta))
                              and math.hypot(*delta[:2])<=.50 and abs(delta[2])<=.65)
                if continuous:
                    dx,dy,yaw = delta
                    reference = math.hypot(dx+REAR_X*(math.cos(yaw)-1),dy+REAR_X*math.sin(yaw))/p["control_dt_s"]
                    if not close(reference,p["vo_speed_m_s"]):
                        return False
                    if "speed_reference_m_s" in p and not close(reference,p["speed_reference_m_s"]):
                        return False
                    if adaptive:
                        lookahead = min(1.60,max(.75,.75+.38*reference))
                elif (p["state"] != "stopped" or p["vo_speed_m_s"] is not None
                      or p.get("speed_reference_m_s") is not None):
                    return False
        if "lookahead_m" in p and not close(p["lookahead_m"],lookahead):
            return False
        mode = p.get("path_mode","bilateral_delaunay")
        if mode not in ("none","bilateral_delaunay","single_boundary"):
            return False
        if mode=="single_boundary":
            if not boundary_supported(p,positions):
                return False
        elif not path_supported(p["path"],p["gate_track_ids"],positions):
            return False
        if p["state"]=="stopped":
            if p["target"] is not None or not close(intended_speed,0.) or not close(intended_steer,0.):
                return False
        elif p["state"]=="driving":
            if not point(p["target"]) or mode=="none":
                return False
            if mode=="bilateral_delaunay" and (len(p["gate_track_ids"])<3 or p["candidate_paths"]<1):
                return False
            target = forward_target(p["path"],lookahead)
            if target is None or math.dist(target,p["target"])>TOL:
                return False
            curvature = 2*target[1]/lookahead**2
            expected_speed = cruise_speed
            if adaptive:
                length,curvature_ahead = preview(p["path"])
                curve_limit = math.sqrt(1./max(.001,curvature_ahead,abs(curvature)))
                path_limit = math.sqrt(3.2*max(.05,length-.55))
                acceleration_limit = reference+1.5*p["control_dt_s"]
                metrics = {"path_length_m":length, "preview_curvature_per_m":curvature_ahead,
                           "pursuit_curvature_per_m":curvature, "curve_speed_limit_m_s":curve_limit,
                           "horizon_speed_limit_m_s":path_limit, "accel_speed_limit_m_s":acceleration_limit}
                if not all(scalar(p[k]) and close(v,p[k]) for k,v in metrics.items()):
                    return False
                expected_speed = min(expected_speed,curve_limit,path_limit,acceleration_limit)
            if not close(intended_speed,expected_speed):
                return False
            angle = math.atan(WHEELBASE*curvature)
            if not close(intended_steer,max(-MAX_STEERING,min(MAX_STEERING,angle))):
                return False
        else:
            return False
        if (odometry_mode!="off" and not row["vo"]["valid"]) or not row["detector_matched"] or not fresh:
            return close(speed,0.) and close(steer,0.)
        return close(speed,intended_speed) and close(steer,intended_steer)
    except (KeyError,TypeError,ValueError,IndexError,OverflowError,ZeroDivisionError):
        return False
