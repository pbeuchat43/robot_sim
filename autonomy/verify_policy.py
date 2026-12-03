# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Independently verify a logged cone-centerline command, using the Python standard library."""
from bisect import bisect_left
import math
from statistics import median

from policy_parameters import PARAMS


TOL = 1e-6
VEHICLE = PARAMS.vehicle
GATES = PARAMS.gates
ROWS = PARAMS.row_evidence
CONE_ESTIMATION = PARAMS.cone_estimation
BOUNDARY = PARAMS.boundary
PURSUIT = PARAMS.pursuit
SPEED = PARAMS.speed
FOOTPRINT = PARAMS.footprint
CONTINUATION = PARAMS.continuation
WHEELBASE = VEHICLE.wheelbase_m
REAR_X = -WHEELBASE/2
LOOKAHEAD = PURSUIT.lookahead_m
CRUISE = PARAMS.modes.cruise_speed_m_per_s
MAX_STEERING = PURSUIT.max_steering_rad
CENTER_CLEARANCE = VEHICLE.half_width_m + VEHICLE.cone_radius_m + FOOTPRINT.centerline_margin_m


def scalar(x):
    return type(x) in (float,int) and math.isfinite(x)


def point(value):
    return isinstance(value,(list,tuple)) and len(value)==2 and all(map(scalar,value))


def close(a,b):
    return abs(a-b) <= TOL


def cone_estimate_positions(cone_estimates):
    positions = {}
    for cone_estimate in cone_estimates:
        i, xy, p = cone_estimate["cone_id"], cone_estimate["xy"], cone_estimate["covariance"]
        if type(i) is not int or i < 1 or i in positions or not point(xy):
            raise ValueError("invalid cone estimate identity or position")
        if len(p)!=2 or not all(map(point,p)) or abs(p[0][1]-p[1][0]) > 1e-9:
            raise ValueError("invalid cone estimate covariance")
        # Small eigenvalue of a symmetric 2x2 covariance. Use a tight numerical
        # tolerance in square metres, independent of the coordinate comparison.
        low = (p[0][0]+p[1][1] - math.hypot(p[0][0]-p[1][1],2*p[0][1]))/2
        if low < -1e-10:
            raise ValueError("indefinite cone estimate covariance")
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


def wide_path_clear(path, gates, positions):
    """Replay the fixed geometry of archived wide-gate-recovery decisions."""
    local = {i:xy for i,xy in positions.items() if -.75 < xy[0] < 4.85 and abs(xy[1]) < 3.}
    for k,(a,b) in enumerate(gates):
        if a not in local or b not in local:
            return False
        u,v = local[a],local[b]
        ex,ey = v[0]-u[0],v[1]-u[1]
        edge = math.hypot(ex,ey)
        start,end = path[k:k+2]
        dx,dy = end[0]-start[0],end[1]-start[1]
        step = math.hypot(dx,dy)
        if not .64-TOL <= edge <= 2.45+TOL or step <= TOL:
            return False
        width = abs(ey) if k == 0 else abs(dx*ey-dy*ex)/step
        if not .62-TOL <= width <= 2.18+TOL:
            return False
        for x,y in local.values():
            f = min(1.,max(0.,((x-start[0])*dx+(y-start[1])*dy)/step**2))
            if math.hypot(x-start[0]-f*dx,y-start[1]-f*dy) < .20-TOL:
                return False
            if edge > 1.78:
                fraction = ((x-u[0])*ex+(y-u[1])*ey)/edge**2
                distance = abs((x-u[0])*ey-(y-u[1])*ex)/edge
                if .22+TOL < fraction < .78-TOL and distance < .45-TOL:
                    return False
    return True


def local_landmark(xy):
    return (GATES.local_min_x_m < xy[0] < GATES.horizon_m + GATES.local_horizon_extension_m
            and abs(xy[1]) < GATES.local_max_abs_y_m)


def unified_path_clear(path, gates, cone_estimates, lookahead=LOOKAHEAD, policy_sha256=None):
    """Rebuild gate and segment tests from the selected path and logged local landmarks."""
    local = {t["cone_id"]:t for t in cone_estimates if local_landmark(t["xy"])}
    stable = {i for i,t in local.items() if t["observation_count"]>=CONE_ESTIMATION.min_confirmed_observation_count}
    previous_heading = previous_width = None
    previous_edge = None
    rows = {"left":[], "right":[]}
    # Old recordings carry the same unified-gate tag. Use their recorded
    # source digest to reproduce the geometric contract that generated them.
    early = policy_sha256=="7582aacec78aa15908219966983ebafb39a6deaf13db8d75515f7a01f13580aa"
    before_row_turn = early or policy_sha256=="25366060b7d3b63611d11fb69eee00fd17c697af1b39583ec5636aa48f779fb9"
    for k,((a,b),start,end) in enumerate(zip(gates,path,path[1:])):
        if a not in local or b not in local or (not early and stable and not {a,b}<=stable):
            return False
        ax,ay = local[a]["xy"]
        bx,by = local[b]["xy"]
        ex,ey = bx-ax,by-ay
        raw = math.hypot(ex,ey)
        dx,dy = end[0]-start[0],end[1]-start[1]
        length = math.hypot(dx,dy)
        if min(raw,length)<=TOL:
            return False
        heading = math.atan2(dy,dx)
        width = abs(ey) if k==0 else abs(dx*ey-dy*ex)/length
        if width+TOL<max(GATES.min_width_m,raw*GATES.min_transverse_fraction):
            return False
        if k==0:
            if (not GATES.root_min_x_m-TOL < dx <= GATES.root_max_x_m+TOL
                    or abs(dy) > GATES.root_lateral_base_m + GATES.root_lateral_per_m*dx + TOL):
                return False
        else:
            narrow = GATES.narrow_bend_rad_per_m*(GATES.narrow_width_m-min(width,previous_width))
            allowance = .72 if early else GATES.bend_base_rad + max(0.,min(GATES.narrow_bend_cap_rad,narrow))
            if (not GATES.min_step_m-TOL <= length <= GATES.max_step_m+TOL
                    or abs(heading) > GATES.max_heading_rad+TOL
                    or abs(math.remainder(heading-previous_heading,2*math.pi)) > allowance+GATES.bend_per_m*length+TOL):
                return False
            prior_min = GATES.min_prior_transverse_fraction*raw
            if early:
                prior_min = max(.62, prior_min)
            if k>=2 and abs(math.cos(previous_heading)*ey-math.sin(previous_heading)*ex)+TOL<prior_min:
                return False
            # Consecutive edges must bound an empty-circumcircle triangle.
            tri = set(previous_edge)|{a,b}
            if len(tri)!=3:
                return False
            other = next(iter(tri-{a,b}))
            px,py = local[other]["xy"]
            tx,ty = px-ax,py-ay
            det = 2*(ex*ty-ey*tx)
            if abs(det)<1e-12:
                return False
            cx = (raw**2*ty-ey*(tx*tx+ty*ty))/det
            cy = (ex*(tx*tx+ty*ty)-raw**2*tx)/det
            for i,t in local.items():
                x,y = t["xy"]
                if i not in tri and math.hypot(x-ax-cx,y-ay-cy)+TOL<math.hypot(cx,cy):
                    return False
        if not before_row_turn:
            far = math.dist(end,(REAR_X,0.))>lookahead+ROWS.anchor_extension_m
            next_vertex = path[min(k+2,len(path)-1)]
            tx,ty = next_vertex[0]-start[0],next_vertex[1]-start[1]
            left,right = (a,b) if tx*(ay-by)-ty*(ax-bx)>0 else (b,a)
            for side,i in (("left",left),("right",right)):
                history = rows[side]
                if history and history[-1]==i:
                    continue
                if far and len(history)>=2:
                    old,mid,new = (local[j]["xy"] for j in (history[-2],history[-1],i))
                    h1 = math.atan2(mid[1]-old[1],mid[0]-old[0])
                    h2 = math.atan2(new[1]-mid[1],new[0]-mid[0])
                    turn = math.remainder(h2-h1,math.tau)
                    deviation = abs(math.sin(turn))*math.dist(mid,new)
                    if deviation>ROWS.far_deviation_m+TOL and abs(turn)>ROWS.far_turn_rad+TOL:
                        return False
                history.append(i)
        previous_edge,previous_width,previous_heading = (a,b),width,heading
        for t in local.values():
            x,y = t["xy"]
            f = min(1.,max(0.,((x-start[0])*dx+(y-start[1])*dy)/length**2))
            if math.hypot(x-start[0]-f*dx,y-start[1]-f*dy)<CENTER_CLEARANCE-TOL:
                return False
            fraction = ((x-ax)*ex+(y-ay)*ey)/raw**2
            perpendicular = abs((x-ax)*ey-(y-ay)*ex)/raw
            if (GATES.interior_end_fraction+TOL < fraction < 1-GATES.interior_end_fraction-TOL
                    and perpendicular+TOL < min(GATES.interior_max_distance_m,GATES.interior_distance_fraction*raw)):
                return False
    return True


def swept_body_clear(steer, distance, points):
    """Independently certify cone-disk separation for a constant Ackermann command."""
    curvature = math.tan(steer)/WHEELBASE
    front = WHEELBASE + VEHICLE.front_overhang_m
    corner = math.hypot(max(front, VEHICLE.rear_overhang_m), VEHICLE.half_width_m)
    for x,y in points:
        if math.hypot(x-REAR_X,y)>distance+corner+VEHICLE.cone_radius_m:
            continue
        # An interval is clear if the separation at its midpoint exceeds the
        # maximum travel of any body point to either end of the interval.
        intervals = [(0.,distance)]
        while intervals:
            lo,hi = intervals.pop()
            s = (lo+hi)/2
            angle = s*curvature
            ca,sa = math.cos(angle),math.sin(angle)
            if abs(curvature)<1e-8:
                rx,ry = REAR_X+s,0.
            else:
                rx,ry = REAR_X+sa/curvature,2*math.sin(angle/2)**2/curvature
            forward = (x-rx)*ca+(y-ry)*sa
            lateral = -(x-rx)*sa+(y-ry)*ca
            longitudinal_gap = max(-VEHICLE.rear_overhang_m-forward,0.,forward-front)
            lateral_gap = max(0.,abs(lateral)-VEHICLE.half_width_m)
            gap = math.hypot(longitudinal_gap,lateral_gap)-VEHICLE.cone_radius_m
            if gap < -TOL:
                return False
            if gap+TOL>=(hi-lo)/2*(1.+abs(curvature)*corner):
                continue
            if hi-lo<1e-7:
                return False
            intervals.extend(((lo,s),(s,hi)))
    return True


def quadratic_coefficients(stations, points, weights):
    """Solve the two weighted quadratic fits by pivoting a 3-by-5 normal system."""
    powers = [sum(w*s**n for w,s in zip(weights,stations)) for n in range(5)]
    matrix = [[powers[i+j] for j in range(3)] +
              [sum(w*s**i*p[axis] for w,s,p in zip(weights,stations,points)) for axis in (0,1)]
              for i in range(3)]
    for i in range(3):
        pivot = max(range(i,3),key=lambda k:abs(matrix[k][i]))
        matrix[i],matrix[pivot] = matrix[pivot],matrix[i]
        scale = matrix[i][i]
        if abs(scale)<1e-12:
            raise ValueError("collinear fit stations")
        matrix[i] = [x/scale for x in matrix[i]]
        for j in range(3):
            if j!=i:
                factor = matrix[j][i]
                matrix[j] = [x-factor*y for x,y in zip(matrix[j],matrix[i])]
    return [row[3:] for row in matrix]


def check_measured_fit(points, fit, angles):
    station = [0.]
    for a,b in zip(points,points[1:]):
        station.append(station[-1]+math.dist(a,b))
    count = BOUNDARY.fit_window_points
    for i,(xy,angle) in enumerate(zip(fit,angles)):
        first = max(0,min(i-count//2,len(points)-count))
        window = points[first:first+count]
        u = [s-station[i] for s in station[first:first+count]]
        a,b,c = quadratic_coefficients(u,window,[1.]*len(u))
        if len(u)>3:
            projected = [[x+t*(y+t*z) for x,y,z in zip(a,b,c)] for t in u]
            weights = [min(1.,BOUNDARY.fit_residual_scale_m/max(1e-12,math.dist(q,v))) for q,v in zip(window,projected)]
            a,b,_ = quadratic_coefficients(u,window,weights)
        if math.dist(a,xy)>TOL or abs(math.remainder(angle-math.atan2(b[1],b[0]),math.tau))>TOL:
            return False
    return True


def fitted_boundary_supported(p, positions):
    """Check a measured row fit, its signed normal offset, and the pursuit polyline."""
    ids = p["boundary_cone_ids"]
    side = {"left": 1, "right": -1}[p["boundary_side"]]
    offset = p["boundary_offset_m"]
    if (not scalar(offset) or offset <= 0 or len(ids)<BOUNDARY.min_chain_points or len(set(ids))!=len(ids)
            or p["gate_cone_ids"] or any(i not in positions for i in ids)):
        return False
    anchors = p["side_anchor_ids"]
    estimates = p["cone_estimates"]
    if p.get("ego_compensation") is False and all(t["observation_count"] == 1 for t in estimates):
        if anchors or any(t["unseen_s"] != 0. for t in estimates):
            return False
        fresh = {t["cone_id"] for t in estimates}
    else:
        # VO/VIO and archived Off recordings with temporal cone estimates.
        fresh = {t["cone_id"] for t in estimates if t["observation_count"]>=CONE_ESTIMATION.min_confirmed_observation_count and t["unseen_s"]<=ROWS.fresh_age_s}
    required_fresh_cones = BOUNDARY.min_fresh_points if anchors else max(BOUNDARY.min_fresh_points, BOUNDARY.cold_min_fresh_points)
    if (p["boundary_source"] != ("history" if anchors else "cold_geometry")
            or any(i not in ids for i in anchors)
            or p["fresh_boundary_ids"] != [i for i in ids if i in fresh] or len(fresh.intersection(ids))<required_fresh_cones):
        return False
    fit = p["boundary_fit_points"]
    angles = p["boundary_tangents_rad"]
    if len(fit)!=len(ids) or len(angles)!=len(ids) or not all(map(point,fit)) or not all(map(scalar,angles)):
        return False
    measured = [positions[i] for i in ids]
    if (math.dist(measured[0],measured[-1]) < BOUNDARY.min_span_m-TOL
            or any(b[0]-a[0] < BOUNDARY.chain_min_dx_m-TOL
                   or not BOUNDARY.chain_min_gap_m-TOL <= math.dist(a,b) <= BOUNDARY.chain_max_gap_m+TOL
                   for a,b in zip(measured,measured[1:]))
            or not check_measured_fit(measured,fit,angles)):
        return False
    separation = -(fit[0][0]-REAR_X)*math.sin(angles[0])+fit[0][1]*math.cos(angles[0])
    if not anchors and not (BOUNDARY.cold_min_separation_m-TOL <= side*separation <= offset+BOUNDARY.cold_separation_extra_m+TOL
                            and abs(angles[0]) <= BOUNDARY.cold_max_heading_rad+TOL):
        return False
    inferred = [(x+side*offset*math.sin(a), y-side*offset*math.cos(a))
                for (x,y),a in zip(fit,angles)]
    logged = p["inferred_centers"]
    if len(logged)!=len(inferred) or any(not point(q) or math.dist(q,c)>TOL for q,c in zip(logged,inferred)):
        return False
    path = [(REAR_X,0.)]+[c for c in inferred if c[0]>REAR_X+BOUNDARY.min_ahead_of_rear_m]
    return (len(path)==len(p["path"]) and
            all(point(q) and math.dist(q,c)<=TOL for q,c in zip(p["path"],path)))


def boundary_supported(p, positions):
    if "boundary_source" in p:
        return fitted_boundary_supported(p,positions)
    # Older logs used chord offsets and fixed evidence cutoffs.
    ids = p["boundary_cone_ids"]
    if (p["boundary_side"] not in ("left","right") or len(ids)<3 or len(set(ids))!=len(ids) or
        any(i not in positions for i in ids) or not p["side_anchor_ids"] or
        any(i not in ids for i in p["side_anchor_ids"]) or p["gate_cone_ids"]):
        return False
    side = 1 if p["boundary_side"]=="left" else -1
    points = [positions[i] for i in ids]
    fresh = {t["cone_id"] for t in p["cone_estimates"] if t["unseen_s"] <= .36 and t["observation_count"] >= 2}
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


def principal_sigma(cone_estimate):
    a,b = cone_estimate["covariance"][0]
    d = cone_estimate["covariance"][1][1]
    return math.sqrt((a+d+math.hypot(a-d,2*b))/2)


def inverse_motion(xy, delta):
    x,y = xy[0]-delta[0], xy[1]-delta[1]
    c,s = math.cos(delta[2]), math.sin(delta[2])
    return (c*x+s*y, -s*x+c*y)


def original_anchors(p):
    """Rebuild the original row chain or the side labels of near bilateral gates."""
    cone_estimates = {t["cone_id"]:t for t in p["cone_estimates"]}
    if p["path_mode"] == "single_boundary":
        sides = dict.fromkeys(p["boundary_cone_ids"], p["boundary_side"])
    else:
        sides = {}
        path = p["path"]
        horizon = p["preferred_lookahead_m"]+ROWS.anchor_extension_m
        for k,(a,b) in enumerate(p["gate_cone_ids"],1):
            if math.dist(path[k],(REAR_X,0.)) > horizon:
                continue
            start,end = path[k-1],path[min(k+1,len(path)-1)]
            ax,ay = cone_estimates[a]["xy"]
            bx,by = cone_estimates[b]["xy"]
            cross = (end[0]-start[0])*(ay-by)-(end[1]-start[1])*(ax-bx)
            sides[a],sides[b] = ("left","right") if cross>0 else ("right","left")
    if any(cone_estimates[i]["observation_count"] < CONE_ESTIMATION.min_confirmed_observation_count or principal_sigma(cone_estimates[i])>CONTINUATION.max_sigma_m
           for i in sides):
        raise ValueError("ineligible continuation origin")
    return {i:cone_estimates[i]["xy"] for i in sides},sides


def continuation_evidence(row):
    """Verify current-frame evidence, the speed-independent limits and full polyline clearance."""
    p = row["policy"]
    path = p["path"]
    if (not CONTINUATION.enabled or p["state"] != "driving" or p["reason"] != "supported_path_continuation"
            or p["continuation_source_mode"] not in ("single_boundary","bilateral_delaunay")
            or p["gate_cone_ids"] or "footprint_sweep_m" not in p or "preferred_lookahead_m" not in p
            or len(path)<2 or not all(map(point,path)) or math.dist(path[0],(REAR_X,0.))>TOL
            or p["ego_compensation"] is not True or not row.get("motion_used",row["vo"])["valid"]):
        return False
    for key,limit in (("continuation_age_s",CONTINUATION.max_duration_s),
                      ("continuation_max_sigma_m",CONTINUATION.max_sigma_m),
                      ("continuation_match_residual_m",CONTINUATION.max_residual_m)):
        if not scalar(p[key]) or not 0<=p[key]<=limit+TOL:
            return False
    support = p["continuation_support_ids"]
    current = p["continuation_current_ids"]
    if (any(type(i) is not int or i<=0 for i in (*support,*current))
            or len(support)!=len(set(support)) or len(current)!=len(set(current)) or len(current)<2):
        return False
    cone_estimates = {t["cone_id"]:t for t in p["cone_estimates"]}
    seen = set(support) & {i for i,t in cone_estimates.items() if t["unseen_s"]==0.}
    if seen!=set(current) or any(cone_estimates[i]["observation_count"]<CONE_ESTIMATION.min_confirmed_observation_count for i in seen):
        return False
    if not close(max(principal_sigma(cone_estimates[i]) for i in seen),p["continuation_max_sigma_m"]):
        return False
    pairs = p["continuation_observations"]
    if len(pairs)!=len(seen) or {pair["cone_id"] for pair in pairs}!=seen:
        return False
    samples = [pair["xy"] for pair in pairs]
    if (not all(map(point,samples)) or len(set(map(tuple,samples)))!=len(samples)
            or any(q not in row["observations"] for q in samples)):
        return False
    positions = [t["xy"] for t in cone_estimates.values()]
    for a,b in zip(path,path[1:]):
        dx,dy = b[0]-a[0], b[1]-a[1]
        length2 = dx*dx + dy*dy
        if length2 <= 0.:
            return False
        for x,y in positions:
            u = min(1.,max(0.,((x-a[0])*dx+(y-a[1])*dy)/length2))
            if math.hypot(x-a[0]-u*dx,y-a[1]-u*dy) < CENTER_CLEARANCE-TOL:
                return False
    return True


def continuation_history(previous, row, anchors, sides, source_mode, source_time):
    """Trace transported anchor means from the source and every retained path vertex from the prior frame."""
    p,prior = row["policy"],previous["policy"]
    d = row.get("motion_used",row["vo"])["delta"]
    if (prior["state"]!="driving" or previous["command"]["speed_m_per_s"]<=0.
            or previous.get("generation")!=row.get("generation")
            or ("sequence" in row and row["sequence"]!=previous["sequence"]+1)
            or len(d)!=3 or not all(map(scalar,d)) or not 0<p["control_dt_s"]<=CONE_ESTIMATION.max_dt_s
            or math.hypot(*d[:2])>CONE_ESTIMATION.max_delta_m or abs(d[2])>CONE_ESTIMATION.max_delta_yaw_rad):
        raise ValueError("interrupted continuation")
    if prior["path_mode"] != "path_continuation":
        source_mode = prior["path_mode"]
        if source_mode not in ("bilateral_delaunay","single_boundary"):
            raise ValueError("no source path")
        anchors,sides = original_anchors(prior)
        source_time = previous["simulation_time_s"]
    if (set(p["continuation_support_ids"])!=set(anchors) or p["continuation_source_mode"]!=source_mode
            or not close(row["simulation_time_s"]-source_time,p["continuation_age_s"])):
        raise ValueError("inconsistent continuation origin")
    projected = [inverse_motion(q,d) for q in prior["path"][1:]]
    first = next((i for i,q in enumerate(projected) if q[0]>REAR_X),len(projected))
    vertices = projected[first:]
    if len(p["path"])!=1+len(vertices) or any(math.dist(u,v)>TOL for u,v in zip(vertices,p["path"][1:])):
        raise ValueError("changed continuation geometry")
    # The Kalman identity K = P_posterior @ inv(R) verifies the logged raw
    # point was the one used for this ID without reusing the assignment solver.
    old_cone_estimates = {t["cone_id"]:t for t in prior["cone_estimates"]}
    new_cone_estimates = {t["cone_id"]:t for t in p["cone_estimates"]}
    for match in p["continuation_observations"]:
        i,z = match["cone_id"],match["xy"]
        predicted = inverse_motion(old_cone_estimates[i]["xy"],d)
        distance = math.hypot(*z)
        rx = (CONE_ESTIMATION.observation_x_std_base_m+CONE_ESTIMATION.observation_x_std_per_m*distance)**2
        ry = (CONE_ESTIMATION.observation_y_std_base_m+CONE_ESTIMATION.observation_y_std_per_m*distance)**2
        ix,iy = (z[0]-predicted[0])/rx, (z[1]-predicted[1])/ry
        posterior = [m+c[0]*ix+c[1]*iy for m,c in zip(predicted,new_cone_estimates[i]["covariance"])]
        if (new_cone_estimates[i]["observation_count"]!=old_cone_estimates[i]["observation_count"]+1 or math.dist(posterior,new_cone_estimates[i]["xy"])>TOL):
            raise ValueError("observation does not reproduce the cone estimate update")
    anchors = {i:inverse_motion(q,d) for i,q in anchors.items()}
    residual = max(math.dist(pair["xy"],anchors[pair["cone_id"]]) for pair in p["continuation_observations"])
    if (not close(residual,p["continuation_match_residual_m"])
            or (source_mode=="bilateral_delaunay" and len({sides[i] for i in p["continuation_current_ids"]})!=2)):
        raise ValueError("uncorroborated original anchors")
    return anchors,sides,source_mode,source_time


def validate_boundary_history(rows, odometry_mode=PARAMS.modes.odometry):
    """Trace boundary labels through observed gates, geometric acquisition, and ego motion."""
    labels = {}
    last_pair_s = last_pair_distance = None
    last_curve_side = last_curve_s = last_curve_distance = None
    travel = 0.
    width = default_offset = None
    origin_xy,origin_sides,source_mode,source_time = {},{},None,None
    try:
        for index, row in enumerate(rows):
            p, vo = row["policy"], row.get("motion_used",row["vo"])
            carrying = p.get("path_mode")=="path_continuation"
            if carrying and (not index or odometry_mode=="off" or not continuation_evidence(row)):
                return False
            discontinuous = p.get("reason") == "missing_or_discontinuous_vo"
            if odometry_mode == "off" and discontinuous and 0 < p["control_dt_s"] <= CONE_ESTIMATION.max_dt_s:
                return False
            if discontinuous or (odometry_mode != "off" and not vo["valid"]):
                labels.clear()
                last_pair_s = last_curve_side = None
                width = None
                if p.get("remembered_width_m") is not None:
                    return False
                continue
            if odometry_mode == "off":
                # Off mode measures travel from the previous issued command.
                if index:
                    travel += rows[index-1]["command"]["speed_m_per_s"] * p["control_dt_s"]
            else:
                travel += math.hypot(*vo["delta"][:2])
            now = row["simulation_time_s"]
            pos = {t["cone_id"]:t["xy"] for t in p["cone_estimates"]}
            labels = {i:s for i,s in labels.items() if i in pos}
            previous_width = width
            if "boundary_offset_mode" in p:
                mode = p["boundary_offset_mode"]
                sample = p["measured_width_m"]
                if sample is not None:
                    if p["path_mode"]!="bilateral_delaunay" or not scalar(sample) or sample<=0:
                        return False
                    gain = -math.expm1(-p["control_dt_s"]/ROWS.width_memory_time_s)
                    width = sample if width is None else width + gain*(sample-width)
                logged_width = p["remembered_width_m"]
                if (width is None)!=(logged_width is None) or (width is not None and not close(width,logged_width)):
                    return False
                use_default = width is None or mode=="fixed"
                if use_default and default_offset is None:
                    default_offset = p["boundary_offset_m"]
                expected_offset = default_offset if use_default else width/2
                if (mode not in ("fixed","remembered") or not scalar(expected_offset) or expected_offset<=0
                        or not close(expected_offset,p["boundary_offset_m"])):
                    return False
            if p["state"] != "driving":
                continue
            if carrying:
                origin_xy,origin_sides,source_mode,source_time = continuation_history(
                    rows[index-1],row,origin_xy,origin_sides,source_mode,source_time)
                continue
            if p.get("path_mode","bilateral_delaunay")=="bilateral_delaunay":
                path = p["path"]
                fresh_ids = {t["cone_id"] for t in p["cone_estimates"] if t.get("unseen_s", math.inf)<=ROWS.fresh_age_s}
                gate_labels = {}
                close_gate_ids = set()
                horizon = p.get("side_anchor_horizon_m",math.inf)
                if "side_anchor_horizon_m" in p and not close(
                        horizon,p.get("preferred_lookahead_m",p["lookahead_m"])+ROWS.anchor_extension_m):
                    return False
                widths = []
                for k,(u,v) in enumerate(p["gate_cone_ids"],1):
                    start,end = path[k-1],path[min(k+1,len(path)-1)]
                    cross = ((end[0]-start[0])*(pos[u][1]-pos[v][1])-
                             (end[1]-start[1])*(pos[u][0]-pos[v][0]))
                    pair = ("left","right") if cross>0 else ("right","left")
                    if math.dist(path[k],(REAR_X,0.)) <= horizon:
                        labels[u],labels[v] = pair
                        close_gate_ids.update((u,v))
                    if "measured_width_m" in p:
                        for i,side in zip((u,v),pair):
                            if gate_labels.setdefault(i,side)!=side:
                                return False
                    if {u,v}<=fresh_ids:
                        widths.append(abs(cross)/math.dist(start,end))
                if "measured_width_m" in p:
                    if (any(sum(gate_labels.get(i)==side for i in fresh_ids)<ROWS.min_fresh_per_side for side in ("left","right"))
                            or not widths or not close(p["measured_width_m"],median(widths))):
                        return False
                    unified = p.get("gate_search")=="unified"
                    if ((unified or p.get("relaxed_gate_width")) and previous_width is not None
                            and abs(median(widths)-previous_width)>ROWS.width_jump_m):
                        if any(sum(gate_labels[i]==side for i in close_gate_ids & fresh_ids)
                               < ROWS.width_jump_min_anchors_per_side for side in ("left","right")):
                            if not unified or abs(path[1][1])>ROWS.entrance_max_lateral_per_m*(path[1][0]-REAR_X)+TOL:
                                return False
                            entry_ids = {i for gate,mid in zip(p["gate_cone_ids"],path[1:])
                                         if math.dist(mid,path[1])<=ROWS.entrance_radius_m for i in gate}
                            stable_ids = {t["cone_id"] for t in p["cone_estimates"] if t["observation_count"]>=CONE_ESTIMATION.min_confirmed_observation_count}
                            corroborated = stable_ids & fresh_ids & entry_ids
                            if any(sum(gate_labels[i]==side for i in corroborated) < ROWS.entrance_min_confirmed_per_side
                                   for side in ("left","right")):
                                return False
                last_pair_s,last_pair_distance = now,travel
                last_curve_side = None
            else:
                side, ids = p["boundary_side"],p["boundary_cone_ids"]
                if "boundary_source" in p:
                    anchors = [i for i in ids if labels.get(i)==side]
                    if (any(labels.get(i,side)!=side for i in ids)
                            or p["side_anchor_ids"] != anchors
                            or p["boundary_source"] != ("history" if anchors else "cold_geometry")):
                        return False
                    if last_pair_s is not None:
                        if (not close(p["since_bilateral_s"],now-last_pair_s)
                                or not close(p["since_bilateral_m"],travel-last_pair_distance)):
                            return False
                    elif p.get("since_bilateral_s") is not None or p.get("since_bilateral_m") is not None:
                        return False
                    labels.update({i:side for i in ids})
                    continue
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


def forward_target(path, lookahead=LOOKAHEAD, *, allow_endpoint=False):
    """Independently bisect the first forward crossing or use the end of an enclosed path."""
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
        if target[0] > REAR_X+PURSUIT.min_target_forward_m:
            return target
    if (allow_endpoint and len(path)>1 and path[-1][0]>REAR_X+PURSUIT.min_target_forward_m
            and all(math.dist(rear,v)<lookahead for v in path)):
        return path[-1]
    return None


def preview(path):
    """Resample independent equal-arc path stations and measure circumscribed curvature."""
    lengths = [0.]
    for a,b in zip(path,path[1:]):
        lengths.append(lengths[-1]+math.dist(a,b))
    horizon = min(SPEED.preview_distance_m, lengths[-1])
    n = max(2, int(horizon/SPEED.preview_spacing_m))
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


def validate_decision(row, cruise_speed=CRUISE, adaptive=PARAMS.modes.adaptive, dt=None,
                      odometry_mode=PARAMS.modes.odometry, previous_issued_speed=0., *, policy_sha256=None):
    """Check logged marginal KFs, consecutive gate support, pursuit, and actuator interlock."""
    try:
        cmd, p = row["command"], row["policy"]
        values = [cmd["speed_m_per_s"],cmd["steering_rad"],p["speed_m_per_s"],p["steering_rad"]]
        fresh = row.get("input_fresh", row["detector_matched"])
        if (not all(map(scalar,values)) or type(row["vo"]["valid"]) is not bool or
            type(row["detector_matched"]) is not bool or type(fresh) is not bool):
            return False
        speed, steer, intended_speed, intended_steer = values
        positions = cone_estimate_positions(p["cone_estimates"])
        lookahead = LOOKAHEAD
        # Historical decisions without speed metadata came from the fixed 0.5 m/s planner.
        if "adaptive" in p or adaptive or cruise_speed != .5:
            if p["adaptive"] is not adaptive or not close(p["cruise_speed_m_per_s"],cruise_speed):
                return False
            if dt is not None and (adaptive or "control_dt_s" in p) and not close(p["control_dt_s"],dt):
                return False
        reference = None
        interval_ok = "control_dt_s" not in p or 0 < p["control_dt_s"] <= CONE_ESTIMATION.max_dt_s
        if odometry_mode == "off":
            motion = row["vo"]
            if (motion["valid"] or motion["delta"] is not None or motion["backend"]!="disabled"
                    or p["ego_compensation"] is not False or p["vo_speed_m_per_s"] is not None):
                return False
            if interval_ok:
                reference = previous_issued_speed
                if not close(p["speed_reference_m_per_s"],reference):
                    return False
            elif p["state"] != "stopped" or p["speed_reference_m_per_s"] is not None:
                return False
        else:
            if p.get("ego_compensation",True) is not True:
                return False
            if adaptive or "speed_reference_m_per_s" in p:
                used = row.get("motion_used",row["vo"])
                delta = used.get("delta") or []
                continuous = (used["valid"] and len(delta)==3 and all(map(scalar,delta))
                              and interval_ok
                              and math.hypot(*delta[:2])<=CONE_ESTIMATION.max_delta_m and abs(delta[2])<=CONE_ESTIMATION.max_delta_yaw_rad)
                if continuous:
                    dx,dy,yaw = delta
                    reference = math.hypot(dx+REAR_X*(math.cos(yaw)-1),dy+REAR_X*math.sin(yaw))/p["control_dt_s"]
                    if not close(reference,p["vo_speed_m_per_s"]):
                        return False
                    if "speed_reference_m_per_s" in p and not close(reference,p["speed_reference_m_per_s"]):
                        return False
                elif (p["state"] != "stopped" or p["vo_speed_m_per_s"] is not None
                      or p.get("speed_reference_m_per_s") is not None):
                    return False
        if adaptive and reference is not None:
            lookahead = max(PURSUIT.adaptive_min_lookahead_m,
                            min(PURSUIT.adaptive_max_lookahead_m,
                                PURSUIT.adaptive_min_lookahead_m + PURSUIT.adaptive_lookahead_time_s*reference))
        preferred_target = "preferred_lookahead_m" in p
        logged_radius = p["preferred_lookahead_m"] if preferred_target else p.get("lookahead_m",lookahead)
        if not scalar(logged_radius) or not close(logged_radius,lookahead):
            return False
        mode = p.get("path_mode","bilateral_delaunay")
        if mode not in ("none","bilateral_delaunay","single_boundary","path_continuation"):
            return False
        if mode=="path_continuation":
            if odometry_mode=="off" or reference is None or not continuation_evidence(row):
                return False
        elif mode=="single_boundary":
            if not boundary_supported(p,positions):
                return False
        elif not path_supported(p["path"],p["gate_cone_ids"],positions):
            return False
        if "gate_search" in p and (p["gate_search"]!="unified" or mode!="bilateral_delaunay"
                or "footprint_sweep_m" not in p or not unified_path_clear(p["path"],p["gate_cone_ids"],p["cone_estimates"],lookahead,policy_sha256)):
            return False
        if p.get("wide_gate_recovery") and (mode != "bilateral_delaunay" or not p.get("relaxed_gate_width")
                or not wide_path_clear(p["path"],p["gate_cone_ids"],positions)):
            return False
        if p["state"]=="stopped":
            if p["target"] is not None or not close(intended_speed,0.) or not close(intended_steer,0.):
                return False
        elif p["state"]=="driving":
            if not point(p["target"]) or mode=="none":
                return False
            if mode=="bilateral_delaunay" and (len(p["gate_cone_ids"])<GATES.min_path_gates or p["best_path_update_count"]<1):
                return False
            if (preferred_target and mode=="bilateral_delaunay" and
                    sum(math.dist(a,b) for a,b in zip(p["path"][1:],p["path"][2:])) < GATES.min_length_after_root_m-TOL):
                return False
            target = forward_target(p["path"],lookahead,allow_endpoint=preferred_target)
            if target is None or math.dist(target,p["target"])>TOL:
                return False
            radius = math.dist((REAR_X,0.),target) if preferred_target else lookahead
            curvature = 2*target[1]/radius**2
            expected_speed = cruise_speed
            if preferred_target:
                if not scalar(p["lookahead_m"]) or not close(radius,p["lookahead_m"]):
                    return False
                reach_limit = cruise_speed*min(1.,radius/lookahead)
                target_limit = math.sqrt(SPEED.max_lateral_accel_m_per_s2/max(SPEED.curvature_floor_per_m,abs(curvature)))
                metrics = {"lookahead_speed_limit_m_per_s":reach_limit, "target_speed_limit_m_per_s":target_limit,
                           "pursuit_curvature_per_m":curvature}
                if not all(scalar(p[k]) and close(v,p[k]) for k,v in metrics.items()):
                    return False
                expected_speed = min(expected_speed,reach_limit,target_limit)
            if adaptive:
                length,curvature_ahead = preview(p["path"])
                curve_limit = math.sqrt(SPEED.max_lateral_accel_m_per_s2/max(SPEED.curvature_floor_per_m,curvature_ahead,abs(curvature)))
                distance = max(SPEED.min_braking_distance_m, length-SPEED.horizon_reserve_m)
                path_limit = math.sqrt(2*SPEED.horizon_brake_m_per_s2*distance)
                acceleration_limit = reference+SPEED.max_accel_m_per_s2*p["control_dt_s"]
                metrics = {"path_length_m":length, "preview_curvature_per_m":curvature_ahead,
                           "pursuit_curvature_per_m":curvature, "curve_speed_limit_m_per_s":curve_limit,
                           "horizon_speed_limit_m_per_s":path_limit, "accel_speed_limit_m_per_s":acceleration_limit}
                if not all(scalar(p[k]) and close(v,p[k]) for k,v in metrics.items()):
                    return False
                expected_speed = min(expected_speed,curve_limit,path_limit,acceleration_limit)
            if "footprint_sweep_m" in p:
                control_dt = p["control_dt_s"]
                next_speed = min(cruise_speed,reference+SPEED.max_accel_m_per_s2*control_dt) if adaptive else cruise_speed
                sweep_speed = max(reference,next_speed)
                distance = max(FOOTPRINT.min_sweep_m, sweep_speed*(control_dt+FOOTPRINT.command_transit_s)
                               + sweep_speed**2/(2*VEHICLE.brake_m_per_s2))
                local = [xy for xy in positions.values() if mode=="path_continuation" or local_landmark(xy)]
                if (not close(p["footprint_sweep_m"],distance)
                        or not swept_body_clear(intended_steer,distance,local)):
                    return False
            if mode=="path_continuation":
                d = math.dist((REAR_X,0.),p["path"][-1])
                reaction = p["control_dt_s"]+FOOTPRINT.command_transit_s
                brake = VEHICLE.brake_m_per_s2
                if (reference <= PARAMS.recovery.still_max_speed_m_per_s
                        or reference*reaction+reference**2/(2*brake) > d+TOL):
                    return False
                limit = math.sqrt((brake*reaction)**2+2*brake*d)-brake*reaction
                cap = min(CONTINUATION.max_speed_m_per_s,limit)
                if not scalar(p["continuation_speed_limit_m_per_s"]) or not close(p["continuation_speed_limit_m_per_s"],cap):
                    return False
                expected_speed = min(expected_speed,cap)
            if not close(intended_speed,expected_speed):
                return False
            angle = math.atan(WHEELBASE*curvature)
            if not close(intended_steer,max(-MAX_STEERING,min(MAX_STEERING,angle))):
                return False
        else:
            return False
        if (odometry_mode!="off" and not row.get("motion_used",row["vo"])["valid"]) or not row["detector_matched"] or not fresh:
            return close(speed,0.) and close(steer,0.)
        if "recovery" in row:
            recovery = row["recovery"]
            if (recovery["state"] in ("waiting","handling","reacquiring","fault")
                    or not recovery["floor"]["grounded"] or not recovery.get("ride_height_returned",True)):
                return close(speed,0.) and close(steer,0.)
            if recovery["state"] == "ramping":
                cap = recovery["speed_cap_m_per_s"]
                if not scalar(cap) or cap < 0.:
                    return False
                intended_speed = min(intended_speed,cap)
            elif recovery["state"] != "driving" or recovery["speed_cap_m_per_s"] is not None:
                return False
        return close(speed,intended_speed) and close(steer,intended_steer)
    except (KeyError,TypeError,ValueError,IndexError,OverflowError,ZeroDivisionError):
        return False
