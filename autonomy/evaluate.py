# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Score a recorded autonomous drive. Only this post-run analysis uses the course survey."""
import hashlib
import json
import math
import os
import subprocess
from collections import Counter, defaultdict
from pathlib import Path
import statistics
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "perception"))
from cone_track import CONES, FLANGE_RADIUS_M, RADIUS_M, WIDTH_M
from classroom_handover import COURSE_NAME as HANDOVER, score as score_handover
from courses import SINGLE_ROW_COURSES
from recorded_schema import decode_record, replay_profile_path
from policy_parameters import PARAMETER_BYTES, PARAMS, PROFILE_ENV, recorded_parameter_file
from verify_policy import validate_boundary_history, validate_decision


VALIDATOR_SHA256 = {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in
                    (Path(__file__),Path(__file__).with_name("verify_policy.py"))}

def lateral(x, y):
    return RADIUS_M - math.hypot(x, y - RADIUS_M)


class SurveyProjection:
    """Nearest-point projection onto the surveyed straight and circular arc segments."""

    def __init__(self, course):
        self.parts, self.ends = [], []
        start = 0.
        for part in course.segments:
            ux, uy = math.cos(part.yaw), math.sin(part.yaw)
            self.parts.append((part.x, part.y, ux, uy, part.curvature, part.length, start))
            self.ends.append((part.x, part.y, ux, uy, start))
            start += part.length
        x, y, yaw = part.at(part.length)
        self.ends.append((x, y, math.cos(yaw), math.sin(yaw), start))

    def project(self, x, y):
        best, station, offset = math.inf, 0., 0.
        for ax, ay, ux, uy, end in self.ends:
            dx, dy = x-ax, y-ay
            squared = dx*dx+dy*dy
            if squared < best:
                best, station, offset = squared, end, ux*dy-uy*dx
        for ax, ay, ux, uy, k, length, start in self.parts:
            dx, dy = x-ax, y-ay
            along, left = dx*ux+dy*uy, ux*dy-uy*dx
            if k:
                # Each surveyed arc spans at most a half turn. Both endpoints are also checked above.
                angle = math.atan2(k*along, 1-k*left)
                travel = angle/k
                left = (1-math.hypot(k*along, 1-k*left))/k
            else:
                travel = along
            if 0 <= travel <= length and left*left < best:
                best, station, offset = left*left, start+travel, left
        return station, offset


def curvature_legs(course):
    start = 0.
    for part in course.segments:
        finish = start + part.length
        if start < course.completion_station_m and part.curvature:
            end = min(finish, course.completion_station_m)
            yield math.copysign(1., part.curvature), start, end, (end-start)*part.curvature
        start = finish


def course_progress(course, rows, stations, cruise_speed=.5):
    """Score every pose in acquisition order. Start-line position alone cannot establish a lap."""
    poses = [r["truth_xy_yaw"] for r in rows]
    length = course.length_m
    # Align the initial position with the start gate if roundoff placed it just
    # before station 0 on a circuit. Unwrap all subsequent adjacent stations.
    progress = [math.remainder(stations[0], length) if course.closed else stations[0]]
    reverse, continuous = 0., True
    for i, (a, b) in enumerate(zip(stations, stations[1:])):
        step = math.remainder(b-a, length) if course.closed else b-a
        chord = math.dist(poses[i][:2], poses[i+1][:2])
        dt = rows[i+1]["simulation_time_s"]-rows[i]["simulation_time_s"]
        # Rear axle to body midpoint adds <6% at the admitted wheel-angle bound.
        continuous &= dt > 0 and chord <= 1.06*cruise_speed*dt + 1e-6 and abs(step) <= 2*chord+.015
        reverse += max(0., -step)
        progress.append(progress[-1]+step)

    gates = [k*length/8 for k in range(1,8)] if course.closed else [course.completion_station_m]
    single_row = course.name in SINGLE_ROW_COURSES
    if single_row:
        gates = [end for _,_,end,_ in curvature_legs(course)] + gates
    passages = []
    start_x, start_y, start_yaw = course.pose(0.)
    ux, uy = math.cos(start_yaw), math.sin(start_yaw)
    start_dx, start_dy = poses[0][0]-start_x, poses[0][1]-start_y
    start_gate = (abs(start_dx*ux+start_dy*uy) <= .12 and abs(ux*start_dy-uy*start_dx) < WIDTH_M/2
                  and math.cos(poses[0][2]-start_yaw) > .5)
    lap = open_finish = None
    travel = 0.
    for i, (s0, s1) in enumerate(zip(progress, progress[1:])):
        previous, current = poses[i], poses[i+1]
        chord = math.dist(previous[:2], current[:2])
        t0, t1 = rows[i]["simulation_time_s"], rows[i+1]["simulation_time_s"]
        if len(passages) < len(gates):
            gate = gates[len(passages)]
            if s0 < gate <= s1:
                f = (gate-s0)/(s1-s0)
                passage = dict(station_m=gate, sequence=rows[i+1]["sequence"], simulation_time_s=t0+f*(t1-t0))
                if single_row and gate == course.completion_station_m:
                    # The finish lies inside the final straight with real cones continuing beyond it.
                    # Station interpolation therefore gives the directed crossing of its normal plane.
                    fx, fy, angle = course.pose(gate)
                    dx = previous[0] + f*(current[0]-previous[0]) - fx
                    dy = previous[1] + f*(current[1]-previous[1]) - fy
                    offset = dy*math.cos(angle)-dx*math.sin(angle)
                    heading = previous[2]+f*math.remainder(current[2]-previous[2], math.tau)
                    if abs(offset) < WIDTH_M/2 and math.cos(heading-angle) > .5:
                        open_finish = dict(passage, left_offset_m=offset,
                                           elapsed_s=passage["simulation_time_s"]-rows[0]["simulation_time_s"])
                        passages.append(passage)
                else:
                    passages.append(passage)
        if course.closed and len(passages) == len(gates) and lap is None:
            a = (previous[0]-start_x)*ux+(previous[1]-start_y)*uy
            b = (current[0]-start_x)*ux+(current[1]-start_y)*uy
            if a < 0 <= b:
                f = -a/(b-a)
                wx = previous[0]+f*(current[0]-previous[0])-start_x
                wy = previous[1]+f*(current[1]-previous[1])-start_y
                offset = wy*ux-wx*uy
                arc = s0+f*(s1-s0)-progress[0]
                distance = travel+f*chord
                if (abs(offset) < WIDTH_M/2 and arc >= .98*length and distance >= .95*length
                        and s1 > s0 and math.cos(current[2]-start_yaw) > .5):
                    lap = dict(sequence=rows[i+1]["sequence"], simulation_time_s=t0+f*(t1-t0),
                               elapsed_s=t0+f*(t1-t0)-rows[0]["simulation_time_s"],
                               left_offset_m=offset, forward_station_m=arc, travelled_m=distance)
        travel += chord

    checks = dict(start_at_gate=start_gate, continuous_survey_progress=continuous and reverse <= .15,
                  ordered_course_gates=len(passages) == len(gates))
    detail = dict(survey_length_m=length, required_station_m=course.completion_station_m,
                  net_forward_progress_m=progress[-1]-progress[0], maximum_station_m=max(progress),
                  reverse_progress_m=reverse, gates=passages)
    if course.closed:
        checks["forward_lap_crossing"] = lap is not None
        detail["lap_crossing"] = lap
    else:
        if single_row:
            checks["forward_finish_crossing"] = open_finish is not None
            detail["open_finish_crossing"] = open_finish
        legs = []
        for sign, start, finish, expected_yaw in curvature_legs(course):
            yaw_change, steered_time, peak = 0., 0., 0.
            for i, (s0, s1) in enumerate(zip(progress, progress[1:])):
                if start <= (s0+s1)/2 < finish:
                    yaw_change += math.remainder(poses[i+1][2]-poses[i][2], math.tau)
                    dt = rows[i+1]["simulation_time_s"]-rows[i]["simulation_time_s"]
                    for t0,t1,cmd in applied_segments(rows[i],dt):
                        if cmd["speed_m_per_s"] > 0 and sign*cmd["steering_rad"] > math.radians(1):
                            steered_time += t1-t0
                            peak = max(peak, sign*cmd["steering_rad"])
            legs.append(dict(start_station_m=start, end_station_m=finish, direction="left" if sign==1 else "right",
                             surveyed_yaw_deg=math.degrees(expected_yaw), driven_yaw_deg=math.degrees(yaw_change),
                             signed_steer_seconds=steered_time, peak_signed_steer_deg=sign*math.degrees(peak),
                             passed=sign*yaw_change >= .5*abs(expected_yaw) and steered_time >= .15))
        checks["opposing_turns"] = {leg["direction"] for leg in legs} == {"left","right"} and all(l["passed"] for l in legs)
        detail["turns"] = legs
    return checks, detail


def distance_to_body(cone, x, y, yaw):
    # Conservative 560 × 290 mm enclosing rectangle around the Slash base.
    dx, dy = cone.x - x, cone.y - y
    along = math.cos(yaw)*dx + math.sin(yaw)*dy
    across = -math.sin(yaw)*dx + math.cos(yaw)*dy
    return math.hypot(max(0., abs(along)-.280), max(0., abs(across)-.145)) - FLANGE_RADIUS_M


def arc_pose(pose, distance, curvature):
    """Integrate from the rear axle, then recover the center between the axles."""
    x,y,yaw = pose
    half_wheelbase = PARAMS.vehicle.wheelbase_m / 2
    delta = distance*curvature
    chord = 2*math.sin(delta/2)/curvature if abs(delta) > 1e-9 else distance
    heading = yaw+delta
    return (x-half_wheelbase*math.cos(yaw)+chord*math.cos(yaw+delta/2)+half_wheelbase*math.cos(heading),
            y-half_wheelbase*math.sin(yaw)+chord*math.sin(yaw+delta/2)+half_wheelbase*math.sin(heading), heading)


def effective_curvature(speed, steer, mode):
    k = math.tan(steer)/PARAMS.vehicle.wheelbase_m
    return math.copysign(min(abs(k),PARAMS.vehicle.lateral_accel_m_per_s2/speed**2),k) if speed > 0 and mode=="limited" else k


def audit_command_timing(rows, fps, delay_ms):
    """Reconstruct the fixed-delay schedule from issued targets, independently of renderer receipts."""
    if not math.isfinite(delay_ms) or delay_ms < 0:
        raise ValueError("invalid fixed command delay")
    ns = 1_000_000_000
    delay_ns = round(delay_ms*1_000_000)
    lag_frames, remainder = divmod(delay_ns*fps, ns)
    offset = remainder/(ns*fps)
    neutral = dict(sequence=0, speed_m_per_s=0., steering_rad=0.)
    active = neutral
    previous_events = []
    schedules = []
    applied = 0
    error = None
    for sequence,row in enumerate(rows,1):
        capture_ns = round((sequence-1)*ns/fps)
        target = row["command"]
        schedule = dict(source_sequence=sequence, capture_sim_ns=capture_ns, apply_sim_ns=capture_ns+delay_ns,
                        speed_m_per_s=target["speed_m_per_s"], steering_rad=target["steering_rad"])
        schedules.append(schedule)
        for field,expected in (("sequence",sequence),("command_schedule",schedule),
                               ("active_command_sequence",active["sequence"]),
                               ("pending_command_count",sequence-1-applied),("applied_commands",previous_events)):
            if row.get(field) != expected and error is None:
                error = f"capture {sequence}: {field} differs from the fixed-delay schedule"
        if error is None and (target.get("sequence") != sequence or
                              abs(row["simulation_time_s"]-(sequence-1)/fps) > 1e-9):
            error = f"capture {sequence}: source command or simulated capture time differs"
        if sequence == len(rows):
            break  # No motion after the final capture, including for zero delay.
        source = sequence-lag_frames
        segments = []
        previous_events = []
        if source > 0:
            if offset:
                segments.append((0.,offset,active))
            active = rows[source-1]["command"]
            previous_events.append(schedules[source-1])
            applied += 1
        segments.append((offset if previous_events else 0.,1/fps,active))
        row["_applied_segments"] = segments
    evidence = dict(scope="entire_recording",delay_ms=delay_ms,submitted_count=len(rows),
                    applied_count=applied,pending_at_end=len(rows)-applied)
    if error:
        evidence["error"] = error
    return error is None,evidence


def applied_segments(first, dt):
    if "_applied_segments" in first:
        return first["_applied_segments"]
    return [(0.,dt,first["command"])]  # Historical recordings had immediate commands.


def replay_steps(first, fps, mode):
    """Replay the original plant grid with extra boundaries for mid-step command changes."""
    pose = tuple(first["truth_xy_yaw"])
    dt = 1/fps
    n = math.ceil(dt*PARAMS.vehicle.integration_rate_hz) if mode=="limited" else 1
    h = dt/n
    state = first.get("plant", {})
    v,s = state.get("speed_m_per_s",0.),state.get("steering_rad",0.)
    grid = [i*h for i in range(1,n)]
    segments = applied_segments(first,dt)
    if len(segments) == 2:
        old, new = (segment[2] for segment in segments)
        if (old["speed_m_per_s"],old["steering_rad"]) == (new["speed_m_per_s"],new["steering_rad"]):
            segments = [(0.,dt,new)]
    for start,finish,cmd in segments:
        target_v,target_s = cmd["speed_m_per_s"],cmd["steering_rad"]
        previous = start
        boundaries = [t for t in grid if start+1e-15 < t < finish-1e-15]
        for end in [*boundaries,finish]:
            interval = end-previous
            if mode == "limited":
                v_next = v + min(PARAMS.vehicle.accel_m_per_s2*interval,max(-PARAMS.vehicle.brake_m_per_s2*interval,target_v-v))
                s_next = s + min(PARAMS.vehicle.steer_rate_rad_per_s*interval,max(-PARAMS.vehicle.steer_rate_rad_per_s*interval,target_s-s))
                ds = (v+v_next)*interval/2
                k = effective_curvature((v+v_next)/2,(s+s_next)/2,mode)
            else:
                v_next,s_next = target_v,target_s
                ds,k = v_next*interval,effective_curvature(v_next,s_next,mode)
            pose = arc_pose(pose,ds,k)
            yield end, pose, v_next, s_next, ds, k
            v,s = v_next,s_next
            previous = end


def state_matches(row, mode, v, s):
    state = row.get("plant")
    if state is None:
        return mode == "ideal"
    k = effective_curvature(v,s,mode)
    expected = {"speed_m_per_s":v,"steering_rad":s,"curvature_m_inv":k,"lateral_accel_m_per_s2":v*v*k}
    return state.get("mode")==mode and all(abs(state.get(key,math.inf)-val)<1e-7 for key,val in expected.items())


def follows_command(first, second, fps, mode="ideal"):
    if abs(second["simulation_time_s"]-first["simulation_time_s"]-1/fps)>1e-8:
        return False
    if mode=="limited" and first.get("plant",{}).get("mode") != mode:
        return False
    for _,end,v,s,_,_ in replay_steps(first,fps,mode):
        pass
    x,y,yaw = second["truth_xy_yaw"]
    return (math.hypot(x-end[0],y-end[1])<1e-7 and abs(math.remainder(yaw-end[2],math.tau))<1e-7
            and state_matches(second,mode,v,s))


def score_cone_ids(rows, cones=CONES):
    """Associate observed, confirmed filter positions to the surveyed cones for scoring only."""
    by_filter = defaultdict(set)
    by_cone = defaultdict(set)
    # A 150 mm survey gate keeps per-frame association local even on a long lap.
    gate = .15
    cells = defaultdict(list)
    for cone in cones:
        cells[math.floor(cone.x/gate), math.floor(cone.y/gate)].append(cone)
    misses = 0
    errors = []
    for row in rows:
        x, y, yaw = row["truth_xy_yaw"]
        c, s = math.cos(yaw), math.sin(yaw)
        for cone_estimate in row["policy"]["cone_estimates"]:
            if cone_estimate["observation_count"] < PARAMS.cone_estimation.min_confirmed_observation_count or cone_estimate["unseen_s"] != 0:
                continue
            u, v = cone_estimate["xy"]
            position = (x+c*u-s*v, y+s*u+c*v)
            ix, iy = (math.floor(value/gate) for value in position)
            candidates = (p for i in range(ix-1,ix+2) for j in range(iy-1,iy+2) for p in cells.get((i,j), ()))
            distance, cone = min(((math.dist(position,(p.x,p.y)), p.id) for p in candidates), default=(math.inf,None))
            if distance > gate:
                misses += 1
                continue
            errors.append(distance)
            by_filter[cone_estimate["cone_id"]].add(cone)
            by_cone[cone].add(cone_estimate["cone_id"])
    return dict(survey_gate_m=gate, associated_filter_ids=len(by_filter), associated_updates=len(errors), unmatched_updates=misses,
                unique_cones=len(by_cone), ids_associated_to_multiple_cones=sum(len(v)>1 for v in by_filter.values()),
                cones_with_multiple_ids=sum(len(v)>1 for v in by_cone.values()),
                median_survey_error_m=statistics.median(errors) if errors else None,
                survey_cone_to_local_cone_ids={c: sorted(ids) for c, ids in sorted(by_cone.items())})


def perimeter(nx, ny):
    """Distinct points on the four edges of the 560 × 290 mm footprint."""
    return ([(.56*i/nx-.28,b) for i in range(nx+1) for b in (-.145,.145)]
            + [(a,.29*i/ny-.145) for i in range(1,ny) for a in (-.28,.28)])


OUTLINES = [(perimeter(nx,ny),max(.56/nx,.29/ny)/2) for nx,ny in ((8,4),(70,37),(560,290))]


def footprint_clearance(pose, projection, cones):
    """An observed edge-point margin and its conservative lower bound for the entire boundary."""
    x,y,yaw = pose
    c,s = math.cos(yaw),math.sin(yaw)
    nearest = math.inf
    for cone in cones:
        dx,dy = cone.x-x,cone.y-y
        gap = math.hypot(max(0.,abs(c*dx+s*dy)-.28), max(0.,abs(-s*dx+c*dy)-.145))-FLANGE_RADIUS_M
        if gap < nearest:
            nearest, cone_id = gap, cone.id
    for outline, allowance in OUTLINES:
        worst = 0.
        for a,b in outline:
            wx,wy = x+c*a-s*b, y+s*a+c*b
            _,off = projection.project(wx,wy)
            if abs(off)>abs(worst):
                worst = off
        margin = WIDTH_M/2-abs(worst)
        if margin < 0 or margin > allowance+.002:
            break
    return margin,margin-allowance,nearest,cone_id


def speed_trial_outcome(view, checks):
    if not checks.get("command_timing",True) or not checks.get("odometry_inputs",True) or not all(checks[key] for key in ("complete","generation","motion_from_commands","steering_from_cones",
                                       "boundary_history","speed_bound","stopped_on_missing_input")):
        return "verification_failed"
    if view["first_departure"] is not None:
        return "left_course"
    if view["certified_lane_margin_m"] <= 0 or view["certified_cone_clearance_m"] <= 0:
        return "clearance_unresolved"
    if view["lap_completed"]:
        return "completed_lap" if all(checks.values()) else "verification_failed"
    return "safe_stop" if view["settled_stop"] else "incomplete"


def score_speed_trial(report, rows, recorded, fps, course, projection, cruise, adaptive):
    """Score the first lap, or all available time when the car never completes one.

    Clearance samples use independently replayed plant states, anchored to the
    observed capture poses and actuator states. Each entire interval is checked
    against the next capture by follows_command. When a lap crosses between
    captures, sweep the last interval only as far as the interpolated crossing.
    """
    lap = report["course_completion"]["lap_crossing"]
    start = rows[0]["simulation_time_s"]
    cutoff = lap["simulation_time_s"] if lap else rows[-1]["simulation_time_s"]
    pose = tuple(rows[0]["truth_xy_yaw"])
    prior_station = projection.project(*pose[:2])[0]
    progress = distance = max_speed = max_lateral = max_sweep_motion = 0.
    raw_lane,lower_lane,raw_cone,cone_id = footprint_clearance(pose,projection,course.cones)
    min_lane,min_lower,min_cone,min_cone_lower = raw_lane,lower_lane,raw_cone,raw_cone
    last_margin,last_cone = lower_lane,raw_cone
    max_dt = 0.
    first = first_lane = first_cone = None
    telemetry = []
    substeps = 0

    def sample_row(row, when, pose, speed, station, sample, lane, flange):
        return dict(sequence=row["sequence"], simulation_time_s=when, sample=sample,
                    x_m=pose[0],y_m=pose[1],yaw_rad=pose[2],station_m=station,forward_progress_m=progress,
                    speed_m_per_s=speed,lane_margin_m=lane,cone_clearance_m=flange)

    def departure(row, when, pose, speed, station, sample, lane, flange, cone_id):
        value = sample_row(row,when,pose,speed,station,sample,lane,flange)
        value.update(kind="both" if lane<0 and flange<0 else "footprint_boundary" if lane<0 else "cone_flange",
                     nearest_cone_id=cone_id)
        return value

    initial = rows[0]
    initial_speed = initial.get("plant",{}).get("speed_m_per_s",0.)
    telemetry.append(sample_row(initial,start,pose,initial_speed,prior_station,"capture",raw_lane,raw_cone))
    if raw_lane < 0 or raw_cone < 0:
        first = departure(initial,start,pose,initial_speed,prior_station,"capture",raw_lane,raw_cone,cone_id)
        first_lane = first if raw_lane<0 else None
        first_cone = first if raw_cone<0 else None
    for a,b in zip(rows,rows[1:]):
        prev_t = a["simulation_time_s"]
        prev_pose = tuple(a["truth_xy_yaw"])
        prev_v = a.get("plant",{}).get("speed_m_per_s",0.)
        for elapsed,p,v,s,ds,k in replay_steps(a,fps,"limited"):
            t = a["simulation_time_s"]+elapsed
            h = t-prev_t
            at_capture = abs(t-b["simulation_time_s"]) < 1e-8
            sample = "capture" if at_capture else "plant_substep"
            if t > cutoff+1e-10:
                fraction = (cutoff-prev_t)/h
                if fraction <= 0:
                    break
                t,h,ds,v = cutoff,h*fraction,ds*fraction,prev_v+(v-prev_v)*fraction
                p = arc_pose(prev_pose,ds,k)
                sample = "lap_crossing"
            elif at_capture:
                p = tuple(b["truth_xy_yaw"])
            station = projection.project(*p[:2])[0]
            progress += math.remainder(station-prior_station,course.length_m)
            prior_station = station
            raw_lane,lower_lane,raw_cone,cone_id = footprint_clearance(p,projection,course.cones)
            # Every body point moves by at most rear-axle arc length plus its
            # rotational travel about that axle. The closer endpoint is at most
            # half a substep away. Distance to a boundary is 1-Lipschitz.
            travel_allowance = .5*ds*(1+math.hypot(.28+.16,.145)*abs(k))
            min_lane = min(min_lane,raw_lane)
            min_lower = min(min_lower,min(lower_lane,last_margin)-travel_allowance)
            min_cone = min(min_cone,raw_cone)
            min_cone_lower = min(min_cone_lower,min(raw_cone,last_cone)-travel_allowance)
            max_sweep_motion = max(max_sweep_motion,travel_allowance)
            max_speed,max_dt = max(max_speed,v),max(max_dt,h)
            max_lateral = max(max_lateral,abs((ds/h)**2*k))
            distance += ds
            if (first_lane is None and raw_lane<0) or (first_cone is None and raw_cone<0):
                event = departure(b,t,p,v,station,sample,raw_lane,raw_cone,cone_id)
                active = next(cmd for _,end,cmd in applied_segments(a,1/fps) if elapsed <= end+1e-15)
                source = active.get("sequence",a["sequence"])
                event.update(previous_command=active,previous_path_mode=rows[source-1]["policy"].get("path_mode") if source else None)
                first = first or event
                if first_lane is None and raw_lane<0:
                    first_lane = event
                if first_cone is None and raw_cone<0:
                    first_cone = event
            if at_capture or t>=cutoff-1e-10:
                telemetry.append(sample_row(b,t,p,v,station,sample,raw_lane,raw_cone))
            substeps += 1
            last_margin,last_cone,prev_t,prev_pose,prev_v = lower_lane,raw_cone,t,p,v
            if t>=cutoff-1e-10:
                break
    elapsed = cutoff-start
    view = dict(evaluator_sha256=VALIDATOR_SHA256,plant="limited",odometry_mode=report.get("odometry_mode","vo"),adaptive=adaptive,configured_speed_m_per_s=cruise,scored_frames=len(rows),
                recorded_frames=recorded,scored_time_s=elapsed,lap_completed=lap is not None,
                stop_at="first_forward_lap_crossing" if lap else "end_of_recording",
                max_scored_substep_s=max_dt,replayed_substeps=substeps,
                rear_axle_travel_m=distance,mean_speed_m_per_s=distance/elapsed,peak_speed_m_per_s=max_speed,
                nominal_lap_speed_m_per_s=course.length_m/elapsed if lap else None,
                peak_lateral_accel_m_per_s2=max_lateral,minimum_sampled_lane_margin_m=min_lane,
                minimum_sampled_cone_clearance_m=min_cone,certified_lane_margin_m=min_lower,
                certified_cone_clearance_m=min_cone_lower,max_between_sample_allowance_m=max_sweep_motion,
                first_departure=first,first_boundary_exit=first_lane,first_cone_contact=first_cone,
                settled_stop=bool(not lap and report["trailing_stop_frames"]>=math.ceil(fps/2)
                                                       and telemetry[-1]["speed_m_per_s"]<.005),
                capture_progress=telemetry)
    report["checks"]["inside_boundary"] = min_lower>0
    report["checks"]["cone_clearance"] = min_cone_lower>0
    report["passed"] = all(report["checks"].values())
    report.update(trial_outcome=speed_trial_outcome(view,report["checks"]),first_departure=first,speed_trial=view,
                  min_body_to_boundary_margin_m=min_lower,min_body_to_cone_clearance_m=min_cone_lower)


def finite_vector3(value):
    return isinstance(value,(list,tuple)) and len(value)==3 and all(
        type(x) in (float,int) and math.isfinite(x) for x in value)


def check_camera_calibration(row, camera_model):
    """Compare stream intrinsics, controller extrinsics and the observed USD origin to the selected rig."""
    from camera_setup import check_grids, from_left, load_profile
    from imu import compose, rotate, rot_rpy

    report = row["camera_calibration"]
    p = load_profile(camera_model)
    check_grids(dict(report["rgb"], camera_model=report["model"], optical_frame=report["optical_frame"],
                     stereo_baseline_m=report["baseline_m"], stereo_left=report["left"], stereo_right=report["right"]),p)
    def check(actual, expected, label):
        if len(actual)!=len(expected) or any(len(a)!=len(b) or not math.dist(a,b)<=1e-6 for a,b in zip(actual,expected)):
            raise ValueError(f"incorrect {label} in recorded camera calibration")
    mount_r = rot_rpy(0,math.radians(20),0)
    mount_t = (-.080,0,.340)
    for key, eye in (("base_from_rgb",p.rgb),("base_from_left",p.left)):
        matrix = eye.mount_from_optical
        axes = compose(mount_r,[r[:3] for r in matrix[:3]])
        t = rotate(mount_r,[r[3] for r in matrix[:3]])
        expected = [[*axis,x+y] for axis,x,y in zip(axes,t,mount_t)]+[[0,0,0,1]]
        check(report[key],expected,key)
    check(report["left_from_right"],from_left(p.left.mount_from_optical,p.right.mount_from_optical),"stereo baseline")
    x,y,yaw = row["truth_xy_yaw"]
    base_r = rot_rpy(0,0,yaw)
    matrix = report["base_from_rgb"][:3]
    t = rotate(base_r,[r[3] for r in matrix])
    check([report["usd_rgb_origin_world_m"]],[[x+t[0],y+t[1],t[2]]],"USD optical origin")
    check(report["usd_rgb_axes_world"],list(zip(*compose(base_r,[r[:3] for r in matrix]))),"USD optical axes")


def check_imu_calibration(cal, saved_profile, fps, camera_model="generic"):
    from imu import profile
    defaults = profile(camera_model=camera_model)
    if not isinstance(saved_profile,dict) or saved_profile.keys()-defaults.keys():
        raise ValueError("missing or unrecognized stored IMU profile")
    expected = dict(defaults,**saved_profile)
    if any(cal[key]!=value for key,value in expected.items()):
        raise ValueError("first capture calibration differs from the configured IMU profile")
    if (cal["frame_id"]!="front_camera_imu" or type(cal["seed"]) is not int or
        type(cal["rate_hz"]) is not int or not fps<=cal["rate_hz"]<=2000):
        raise ValueError("invalid IMU frame, seed or sensor frequency")
    if "accel_rate_hz" in expected and (type(cal["accel_rate_hz"]) is not int or not 0<cal["accel_rate_hz"]<=cal["rate_hz"]
            or cal["rate_hz"]%cal["accel_rate_hz"]):
        raise ValueError("invalid native accelerometer sample rate")
    for key in ("gyro_noise_density","accel_noise_density","gyro_random_walk",
                "accel_random_walk","gravity_m_per_s2","gyro_bias_std","accel_bias_std"):
        value = cal[key]
        if (type(value) not in (float,int) or not math.isfinite(value) or
            (value<0 if key.endswith("bias_std") else value<=0)):
            raise ValueError(f"invalid calibrated {key}")
    offset, rpy = cal["mount_offset_m"],cal["mount_rpy_deg"]
    if not finite_vector3(offset) or not finite_vector3(rpy):
        raise ValueError("invalid IMU housing offset or orientation")

    # Rotate each IMU basis vector into the stereo housing (forward, left, up).
    # Axes are columns. Then express each axis and the origin in the left
    # optical camera and in the measured pitched camera mount on the chassis.
    cr,cp,cy = (math.cos(math.radians(angle)) for angle in rpy)
    sr,sp,sy = (math.sin(math.radians(angle)) for angle in rpy)
    axes = [(cp*cy,cp*sy,-sp), (sr*sp*cy-cr*sy,sr*sp*sy+cr*cy,sr*cp),
            (cr*sp*cy+sr*sy,cr*sp*sy-sr*cy,cr*cp)]
    c,s = math.cos(math.radians(20)),math.sin(math.radians(20))
    def into_frame(x,y,z,frame):
        return (-y,-z,x) if frame=="left_from_imu" else (c*x+s*z,y,-s*x+c*z)
    calibrated = {}
    if camera_model != "generic":
        from camera_setup import from_left, load_profile, mount_from_imu

        physical = load_profile(camera_model)
        mount_imu = mount_from_imu(physical, expected)
        calibrated["left_from_imu"] = from_left(physical.left.mount_from_optical, mount_imu)
        base_axes = [into_frame(*v,"base_from_imu") for v in zip(*(row[:3] for row in mount_imu[:3]))]
        base_t = into_frame(*(row[3] for row in mount_imu[:3]),"base_from_imu")
        calibrated["base_from_imu"] = [[*row,origin+t] for row,origin,t in zip(zip(*base_axes),(-.080,0,.340),base_t)]+[[0,0,0,1]]
    for frame,origin in (("left_from_imu",(.0325,0,0)),("base_from_imu",(-.080,0,.340))):
        matrix = cal[frame]
        if (not isinstance(matrix,list) or len(matrix)!=4 or any(not isinstance(row,list)
                or len(row)!=4 or any(type(v) not in (int,float) or not math.isfinite(v) for v in row)
                for row in matrix) or matrix[3]!=[0,0,0,1]):
            raise ValueError(f"{frame} is not a homogeneous 4x4 transform")
        a,b,d = [row[:3] for row in matrix[:3]]
        cross = (a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0])
        if (any(abs(math.hypot(*axis)-1)>1e-6 for axis in (a,b,d))
                or abs(sum(u*v for u,v in zip(a,b)))>1e-6 or math.dist(cross,d)>1e-6):
            raise ValueError(f"{frame} is not right-handed and orthonormal")
        if calibrated:
            if any(math.dist(a,b)>1e-6 for a,b in zip(calibrated[frame],matrix)):
                raise ValueError(f"{frame} disagrees with the selected physical sensor")
            continue
        columns = list(zip(*matrix[:3]))
        expected_origin = [u+v for u,v in zip(origin,into_frame(*offset,frame))]
        if (math.dist(columns[3],expected_origin)>1e-6 or
            any(math.dist(col,into_frame(*axis,frame))>1e-6 for col,axis in zip(columns,axes))):
            raise ValueError(f"{frame} disagrees with the camera mount and IMU profile")


def check_imu_batch(row, evidence, fps, ros=False):
    """Match every native registration receipt to the complete calibrated sensor clock."""
    motion, samples, seq = row["vo"], row["imu_samples"], row["sequence"]
    if "vo_before_test_dropout" in row:
        native = row["vo_before_test_dropout"]
        if motion != dict(native,valid=False,delta=None,reason="test_vio_dropout"):
            raise ValueError("the test dropout altered other native VIO evidence")
        motion = native
    stamp = row["stereo_timestamp_ns"]
    ns = 1_000_000_000
    if (type(stamp) is not int or stamp != 2*ns + round((seq-1)*ns/fps)
            or motion["timestamp_ns"]!=stamp or (not ros and motion["image_timestamp_ns"]!=stamp)):
        raise ValueError("stereo and native pose timestamps do not agree with the capture clock")
    if not ros and motion["native_mode"]!="Multisensor":
        raise ValueError("native VIO fusion mode was not Multisensor")
    if seq==1:
        rate = row["imu_calibration"]["rate_hz"]
        if type(rate) is not int or not 1<=rate<=2000:
            raise ValueError("invalid sensor rate in IMU calibration")
        evidence.update(imu_rate_hz=rate, accel_rate_hz=row["imu_calibration"].get("accel_rate_hz",rate))
        if not ros:
            evidence.update(native_mode=motion["native_mode"],
                        stereo_anchor_available=False, stereo_anchors=0, supported_visual_deltas=0,
                        native_gravity_frames=0, first_native_gravity_sequence=None,
                        native_warming_up_frames=0, native_warmup_status_frames=0,
                        first_stereo_timestamp_ns=stamp)
    rate = evidence["imu_rate_hz"]
    count_field = "imu_published_samples" if ros else "imu_registered_samples"
    total = evidence[count_field]
    if not isinstance(samples,list) or not samples:
        raise ValueError("VIO capture has no native IMU batch")
    previous = evidence.get("last_stereo_timestamp_ns",ns)
    for sample in samples:
        total += 1
        t = sample["timestamp_ns"]
        if type(t) is not int or t!=ns+round(total*ns/rate) or not previous<t<=stamp:
            raise ValueError("missing, duplicated or future IMU observation on the calibrated clock")
        if not all(finite_vector3(sample[key]) for key in ("angular_velocity_rad_per_s","specific_force_m_per_s2")):
            raise ValueError("non-finite or malformed inertial observation")
        accel_rate = evidence["accel_rate_hz"]
        if accel_rate != rate:
            accel_index = total // (rate//accel_rate)
            accel_stamp = ns + round(accel_index*ns/accel_rate)
            if sample.get("accel_timestamp_ns") != accel_stamp:
                raise ValueError("accelerometer sample misses its calibrated native clock")
            if (accel_stamp == evidence.get("last_accel_timestamp_ns") and
                    sample["specific_force_m_per_s2"] != evidence["last_accel_measurement_m_per_s2"]):
                raise ValueError("held accelerometer sample changed before its next sensor tick")
            evidence.update(last_accel_timestamp_ns=accel_stamp,last_accel_measurement_m_per_s2=sample["specific_force_m_per_s2"])
        previous = t
    if ns+round((total+1)*ns/rate)<=stamp:
        raise ValueError("IMU batch ended before its final scheduled sample")
    evidence.setdefault("first_imu_timestamp_ns", samples[0]["timestamp_ns"])
    evidence.update(last_imu_timestamp_ns=samples[-1]["timestamp_ns"],last_stereo_timestamp_ns=stamp)
    evidence[count_field] = total
    if ros:
        if row["stereo_capture"]["imu_published_samples"] != total:
            raise ValueError("ROS IMU publication count differs from the calibrated sensor batch")
        return
    receipt = motion["imu"]
    if (receipt["registered_count"]!=len(samples) or receipt["registered_total"]!=total
            or receipt["first_timestamp_ns"]!=samples[0]["timestamp_ns"]
            or receipt["last_timestamp_ns"]!=samples[-1]["timestamp_ns"]):
        raise ValueError("native IMU registration receipt does not match the logged sensor batch")
    if motion["reason"] in ("initializing","initializing_after_gap"):
        if (motion["valid"] or motion["observations_left"] < PARAMS.odometry.min_left_observations
                or motion["observations_right"] < PARAMS.odometry.min_right_observations):
            raise ValueError("invalid stereo anchor")
        evidence["stereo_anchor_available"] = True
        evidence["stereo_anchors"] += 1
    elif motion["valid"]:
        if (motion["reason"]!="tracked" or not evidence["stereo_anchor_available"]
                or motion["observations_left"] < PARAMS.odometry.min_left_observations or not finite_vector3(motion["delta"])):
            raise ValueError("native VIO delta lacks continuous visual support")
        evidence["supported_visual_deltas"] += 1
    else:
        evidence["stereo_anchor_available"] = False
    if motion["gravity_rig_m_per_s2"] is not None:
        if not finite_vector3(motion["gravity_rig_m_per_s2"]):
            raise ValueError("malformed native gravity estimate")
        if evidence["native_gravity_frames"]==0:
            evidence["first_native_gravity_sequence"] = seq
        evidence["native_gravity_frames"] += 1
    if motion.get("native_warming_up") is not None:
        if type(motion["native_warming_up"]) is not bool:
            raise ValueError("invalid native tracker warmup status")
        evidence["native_warmup_status_frames"] += 1
        evidence["native_warming_up_frames"] += int(motion["native_warming_up"])



def check_odometry_inputs(rows, mode, fps, explicit=True, imu_profile=None, camera_model="generic", motion_filter_version=0,
                          pan_config=None, pan_truth_path=None, backend="desktop-reference", ros_configuration_id=None):
    """Audit the source mode throughout the recording, including captures after the first lap."""
    backends = {"vo":"nvidia_cuvslam_stereo","vio":"nvidia_cuvslam_stereo_inertial","off":"disabled"}
    ros = backend == "isaac-ros" and mode != "off"
    if ros:
        backends[mode] = "isaac_ros_visual_slam"
    evidence = dict(scope="entire_recording", recorded_frames=len(rows), expected_backend=backends[mode],
                    unchanged_unobserved_cone_estimate_updates=0)
    count_field = "imu_published_samples" if ros else "imu_registered_samples"
    evidence[count_field] = 0
    previous_ros_epoch = None
    cone_estimates = {}
    try:
        for row in rows:
            m,p = row["vo"],row["policy"]
            evidence["checked_through_sequence"] = row["sequence"]
            # Historical VO recordings predate the mode field. No other mode
            # may be inferred from absent metadata.
            if row.get("odometry_mode",None if explicit else "vo")!=mode:
                raise ValueError("mode does not match run settings")
            if (explicit or "backend" in m) and m.get("backend")!=backends[mode]:
                raise ValueError("estimator backend differs from selected mode")
            if ros:
                capture = row["stereo_capture"]
                if (m["mode"] != mode or m["configuration_id"] != ros_configuration_id or
                        not ros_configuration_id or m["timestamp_ns"] != row["stereo_timestamp_ns"] or
                        m["capture_sequence"] != capture["sequence"] or capture["sequence"] != row["sequence"] or
                        m["acquisition_ns"] != row["acquisition_ns"] or m["camera_generation"] != row["generation"] or
                        capture["generation"] != row["generation"] or
                        any(m[k] != capture[k] for k in ("source_id","calibration_id","clock_domain","exposure_midpoint_ns"))):
                    raise ValueError("ROS estimate and renderer capture identities differ")
                epoch = (m["estimator_generation"],m["association_epoch"],m["tracking_epoch"],
                         m["camera_generation"],m["clock_domain"],m["calibration_id"])
                if m["valid"] and (m["reason"] != "tracked" or previous_ros_epoch != epoch or not finite_vector3(m["delta"])):
                    raise ValueError("ROS delta lacks consecutive accepted poses in one continuity epoch")
                previous_ros_epoch = epoch if "estimate_sequence" in m else None
            if row["sequence"]==1 and camera_model!="generic":
                check_camera_calibration(row,camera_model)
                evidence["camera_calibration_verified"] = True
            if mode=="vio":
                if row["sequence"]==1:
                    check_imu_calibration(row["imu_calibration"],imu_profile,fps,camera_model)
                    evidence["imu_calibration_verified"] = True
                elif "imu_calibration" in row and row["imu_calibration"]!=rows[0]["imu_calibration"]:
                    raise ValueError("IMU calibration changed during recording")
                check_imu_batch(row,evidence,fps,ros=ros)
            elif row.get("imu_samples") or m.get("imu"):
                raise ValueError("IMU input found outside VIO mode")
            if mode=="off":
                if (m["valid"] is not False or m["delta"] is not None or m.get("reason")!="odometry_disabled"
                        or p.get("ego_compensation") is not False or p["vo_speed_m_per_s"] is not None):
                    raise ValueError("off mode reported an estimate or ego compensation")
                for cone_estimate in p["cone_estimates"]:
                    prior = cone_estimates.get(cone_estimate["cone_id"])
                    if prior and cone_estimate["observation_count"]==prior["observation_count"] and cone_estimate["unseen_s"]>0:
                        if math.dist(prior["xy"],cone_estimate["xy"])>1e-8:
                            raise ValueError("unobserved cone estimate moved with odometry disabled")
                        evidence["unchanged_unobserved_cone_estimate_updates"] += 1
                cone_estimates = {cone_estimate["cone_id"]:cone_estimate for cone_estimate in p["cone_estimates"]}
            elif (explicit and p.get("ego_compensation") is not True):
                raise ValueError("enabled estimator did not select ego compensation")
        if motion_filter_version not in (0,1,2) or any(("motion_used" in row)!=bool(motion_filter_version) for row in rows):
            raise ValueError("delivered motion history does not match selected filter version")
        if pan_config is not None or any("pan" in row or "chassis_imu_samples" in row for row in rows):
            from audit_pan import check_pan_inputs
            evidence["pan"] = check_pan_inputs(rows, pan_config or {}, fps, truth_path=pan_truth_path)
        if motion_filter_version:
            from audit_motion import audit_screened_motion
            if mode!="vio":
                raise ValueError("motion screening requires stereo-inertial inputs")
            evidence["motion_sources"]=audit_screened_motion(rows,fps,version=motion_filter_version)
        if mode=="vio" and not evidence[count_field]:
            raise ValueError("VIO has no inertial observations")
    except (KeyError,IndexError,ValueError,TypeError,OverflowError) as error:
        evidence["error"] = str(error)
        return False,evidence
    return True,evidence


def evaluate(run, expected, fps, course_name="bend"):
    from variable_s import DESIGN_COURSES
    run = Path(run)
    config_path = run/"setup.json"
    setup = decode_record(config_path.read_bytes()) if config_path.is_file() else {}
    source = replay_profile_path(recorded_parameter_file(run, setup))
    if source.read_bytes() != PARAMETER_BYTES:
        # Module-level defaults and independent verifiers bind once per process.
        env = dict(os.environ, **{PROFILE_ENV: str(source)})
        subprocess.run([sys.executable, __file__, run.resolve(), str(expected), str(fps), course_name],
                       env=env, check=True)
        return json.loads((run/"verification.json").read_text())
    config = setup.get("settings",{})
    handover = course_name == HANDOVER
    single_row = course_name in SINGLE_ROW_COURSES
    if single_row:
        import importlib.util
        if not all(importlib.util.find_spec(package) for package in ("numpy", "scipy")):
            # The shared exact row-segment/rectangle scorer lives in the numeric environment.
            root = Path(__file__).resolve().parents[1]
            numeric = root/".local/detector/.pixi/envs/default/bin/python"
            isaac = Path(os.environ.get("ISAAC_SIM_ROOT", root/".local/isaac-sim-6.2.0"))
            bundle = isaac/"exts/omni.pip.compute/pip_prebundle"
            env = dict(os.environ, PYTHONPATH=os.pathsep.join(filter(None, (str(bundle), os.environ.get("PYTHONPATH")))))
            env[PROFILE_ENV] = str(source)
            subprocess.run([numeric, __file__, run.resolve(), str(expected), str(fps), course_name], env=env, check=True)
            return json.loads((run/"verification.json").read_text())
    if course_name in DESIGN_COURSES:
        # Use the same workstation numeric environments as the detector and native controller.
        # The supervisor itself also runs under bare system Python.
        import importlib.util
        handling = bool(config.get("handling_event"))
        if importlib.util.find_spec("numpy") and importlib.util.find_spec("scipy"):
            if handling:
                from score_reposition import score_reposition
                verdict = score_reposition(run)
                (run/"verification.json").write_text(json.dumps(verdict, indent=2, allow_nan=False)+"\n")
                return verdict
            from split_sensor import score
            return score(run,expected,fps,course_name)
        root=Path(__file__).resolve().parents[1]
        interpreter=root/".local/detector/.pixi/envs/default/bin/python"
        isaac=Path(os.environ.get("ISAAC_SIM_ROOT",root/".local/isaac-sim-6.2.0"))
        bundle=isaac/"exts/omni.pip.compute/pip_prebundle"
        env=dict(os.environ,PYTHONPATH=os.pathsep.join(filter(None,(str(bundle),os.environ.get("PYTHONPATH")))))
        env[PROFILE_ENV] = str(source)
        if handling:
            # A completed negative trial has a valid report and a false verdict.
            proc = subprocess.run([interpreter, Path(__file__).with_name("score_reposition.py"), run.resolve()],
                                  env=env, stdout=subprocess.PIPE, text=True)
            if not proc.stdout.strip():
                proc.check_returncode()
            verdict = json.loads(proc.stdout)
            if proc.returncode != (0 if verdict["passed"] else 1):
                raise RuntimeError("reposition scorer exit status disagrees with its report")
            (run/"verification.json").write_text(proc.stdout)
            return verdict
        else:
            subprocess.run([interpreter,Path(__file__).with_name("split_sensor.py"),run.resolve(),
                            str(expected),str(fps),course_name],env=env,check=True)
        return json.loads((Path(run)/"verification.json").read_text())
    cruise, adaptive, mode = config.get("speed_m_per_s",.5), config.get("adaptive",False), config.get("plant","ideal")
    odometry_mode = config.get("odometry","vo")
    if odometry_mode not in ("vo","vio","off"):
        raise ValueError(f"unsupported odometry mode {odometry_mode}")
    if mode not in ("ideal","limited") or type(adaptive) is not bool or not 0 < cruise <= PARAMS.vehicle.max_command_speed_m_per_s:
        raise ValueError("unsupported logged speed, controller or plant configuration")
    layout = config.get("cone_layout", "authored")
    if course_name == "bend":
        from courses import legacy_missing_cones
        omitted = set(legacy_missing_cones("bend")) if layout == "missing" else set()
        course, cones = None, [c for c in CONES if c.id not in omitted]
    else:
        from courses import get_course
        course = get_course(course_name, layout)
        cones = course.cones
    trial = course is not None and course.closed and mode == "limited"
    projection = SurveyProjection(course) if course and not handover else None
    with (run / "frames.jsonl").open() as f:
        rows = [decode_record(line) for line in f]
    if len(rows) < 2:
        raise ValueError("two or more captures required to evaluate the drive")
    recorded = len(rows)
    timing_evidence = full_motion_ok = None
    if "command_delay_ms" in config or "command_schedule" in rows[0]:
        timing_ok,timing_evidence = audit_command_timing(rows,fps,config.get("command_delay_ms",0))
        full_motion_ok = state_matches(rows[0],mode,0.,0.) and all(
            follows_command(a,b,fps,mode) for a,b in zip(rows,rows[1:]))
    imu_profile = setup.get("imu_profile")
    if imu_profile is None and config.get("imu_profile") is None:
        imu_profile = {}  # Historical runs with no override used the bundled defaults.
    input_check, input_evidence = check_odometry_inputs(rows, odometry_mode, fps, explicit="odometry" in config,
                                                        imu_profile=imu_profile,camera_model=config.get("camera_model","generic"),
                                                        motion_filter_version=setup.get("motion_filter_version",0), pan_config=config,
                                                        pan_truth_path=run/"pan-truth.jsonl",
                                                        backend=config.get("odometry_backend","desktop-reference"),
                                                        ros_configuration_id=setup.get("ros_odometry_configuration_id"))
    complete = recorded==expected and all(r["sequence"]==i for i,r in enumerate(rows,1))
    recording_rate = (recorded-1)*1e9/(rows[-1]["acquisition_ns"]-rows[0]["acquisition_ns"])
    if handover:
        course_detail, offsets = score_handover(course, rows, fps)
        rows = rows[:len(offsets)]
    if trial or single_row:
        full_stations = [projection.project(*r["truth_xy_yaw"][:2])[0] for r in rows]
        _,full_course = course_progress(course,rows,full_stations,cruise)
        crossing = full_course["open_finish_crossing" if single_row else "lap_crossing"]
        if crossing:
            rows = rows[:next(i for i,r in enumerate(rows,1) if r["sequence"]==crossing["sequence"])]
    poses = [r["truth_xy_yaw"] for r in rows]
    x, y, yaw = poses[0]
    errors = []
    clearance = float("inf")
    outer_offset = 0.
    outline = [(a,b) for a in (-.28,.28) for b in (-.145,.145)]
    if course:
        # The farthest perimeter point is at most 36.25 mm from a sample.
        # Subtract that allowance from the new courses' scored boundary margin.
        outline += [(i*.07,b) for i in range(-3,4) for b in (-.145,.145)]
        outline += [(a,i*.0725) for i in range(-1,2) for a in (-.28,.28)]
    for row, (tx, ty, heading) in zip(rows, poses):
        motion = row["vo"]
        if odometry_mode!="off" and motion["valid"]:
            dx, dy, angle = motion["delta"]
            x, y = x + math.cos(yaw)*dx - math.sin(yaw)*dy, y + math.sin(yaw)*dx + math.cos(yaw)*dy
            yaw += angle
        if odometry_mode!="off":
            errors.append(math.hypot(x-tx, y-ty))
        if single_row or handover:
            continue  # The measured row and its flanges are checked on every replayed subarc below.
        clearance = min(clearance, min(distance_to_body(p, tx, ty, heading) for p in cones))
        c, sn = math.cos(heading), math.sin(heading)
        for a, b in outline:
            xx, yy = tx+a*c-b*sn, ty+a*sn+b*c
            offset = projection.project(xx, yy)[1] if projection else lateral(xx, yy)
            outer_offset = max(outer_offset, abs(offset))
    if handover:
        boundary_margin = course_detail["minimum_body_boundary_margin_m"]
        clearance = course_detail["minimum_flange_gap_m"]
        progress = course_detail["station_m"]
        course_checks = dict(finish_reached=course_detail["outcome"] == "finish")
    elif projection:
        stations, offsets = zip(*(projection.project(*p[:2]) for p in poses))
        course_checks, course_detail = course_progress(course, rows, stations, cruise)
        progress = course_detail["net_forward_progress_m"]
        if single_row:
            from single_row_score import score_sweep
            sweep = score_sweep(course, projection, rows, fps, mode)
            boundary_margin = sweep["minimum_swept_row_margin_m"]
            clearance = sweep["minimum_swept_body_to_cone_flange_m"]
            course_detail["scored_through_sequence"] = rows[-1]["sequence"]
            course_detail["recorded_frames"] = recorded
        else:
            outer_offset += .0725/2
            course_detail["footprint_sampling_allowance_m"] = .0725/2
            boundary_margin = WIDTH_M/2-outer_offset
    else:
        progress = RADIUS_M * (math.atan2(poses[-1][0], RADIUS_M-poses[-1][1])
                               - math.atan2(poses[0][0], RADIUS_M-poses[0][1]))
        offsets = [lateral(*p[:2]) for p in poses]
        course_checks, course_detail = {}, {}
        boundary_margin = WIDTH_M/2-outer_offset
    n = len(rows)
    rate = (n-1)*1e9/(rows[-1]["acquisition_ns"]-rows[0]["acquisition_ns"]) if n > 1 else recording_rate
    valid = sum(r["vo"]["valid"] for r in rows[1:])
    matched = sum(r["detector_matched"] for r in rows)
    distance = sum(math.dist(a[:2], b[:2]) for a,b in zip(poses, poses[1:]))
    commands = [r["command"] for r in rows]
    moving = [c["speed_m_per_s"] > 0 for c in commands]
    moving_indices = [i for i, drive in enumerate(moving) if drive]
    policy_states, path_modes, driving_modes = Counter(), Counter(), Counter()
    for r in rows:
        p = r["policy"]
        policy_states[p["state"]] += 1
        path_mode = p.get("path_mode", "bilateral_delaunay" if p["state"] == "driving" else "none")
        path_modes[path_mode] += 1
        if r["command"]["speed_m_per_s"] > 0:
            driving_modes[path_mode] += 1
    checks = dict(complete=complete,
                  generation=len({r["generation"] for r in rows}) == 1,
                  odometry_inputs=input_check,
                  steering_from_cones=all(validate_decision(r,cruise,adaptive,1/fps,odometry_mode,
                                                           rows[i-1]["command"]["speed_m_per_s"] if i else 0.,
                                                           policy_sha256=setup.get("policy_sha256"))
                                          for i,r in enumerate(rows)),
                  boundary_history=validate_boundary_history(rows,odometry_mode),
                  motion_from_commands=full_motion_ok if full_motion_ok is not None else (
                      state_matches(rows[0],mode,0.,0.) and all(follows_command(a,b,fps,mode) for a,b in zip(rows,rows[1:]))),
                  detector_delivery=(matched == n),
                  progress=progress >= min(5., .7*(n-1)*cruise/fps),
                  inside_boundary=boundary_margin > 0, cone_clearance=clearance > 0,
                  speed_bound=all(0 <= c["speed_m_per_s"] <= cruise+1e-8 for c in commands),
                  stopped_on_missing_input=all(r["command"]["speed_m_per_s"]==0 for r in rows
                                              if (odometry_mode!="off" and not r["vo"]["valid"]) or not r.get("input_fresh",r["detector_matched"])))
    center_rms = math.sqrt(statistics.mean(v*v for v in offsets))
    if handover:
        # Flange overlap is an advisory in the classroom experiment.
        del checks["cone_clearance"]
        checks["inside_boundary"] = course_detail["first_departure"] is None
    elif course:
        course_checks["bounded_center_tracking"] = center_rms < WIDTH_M/4
    if odometry_mode!="off":
        checks[odometry_mode+"_tracking"] = valid >= .9*(n-1)
    checks.update(course_checks)
    if timing_evidence is not None:
        checks["command_timing"] = timing_ok
    metrics = dict(mode=odometry_mode,backend=rows[-1]["vo"].get("backend"),estimated=odometry_mode!="off",
                   scored_frames=n,
                   valid_deltas=valid if errors else None, intervals=n-1 if errors else None,
                   final_position_error_m=errors[-1] if errors else None,
                   max_position_error_m=max(errors) if errors else None,
                   final_yaw_error_deg=math.degrees(math.remainder(yaw-poses[-1][2], math.tau)) if errors else None,
                   input_evidence=input_evidence)
    report = dict(passed=all(checks.values()),checks=checks,course=course_name,course_completion=course_detail,
                  frames=n,exact_detector_results=matched,
                  camera_model=config.get("camera_model","generic"), odometry_mode=odometry_mode, odometry_metrics=metrics,
                  distance_travelled_m=distance, course_progress_m=progress,
                  initial_center_offset_m=offsets[0],final_center_offset_m=offsets[-1],
                  rms_center_offset_m=center_rms,
                  max_center_offset_m=max(map(abs,offsets)), min_body_to_cone_clearance_m=clearance,
                  min_body_to_boundary_margin_m=boundary_margin, measured_capture_hz=rate,
                  target_hz=fps,policy_states=dict(policy_states),path_mode_frames=dict(path_modes),
                  driving_commands_by_mode=dict(driving_modes),drive_commands=sum(moving),
                  driving_segments=sum(on and (i == 0 or not moving[i-1]) for i,on in enumerate(moving)),
                  trailing_stop_frames=n-1-moving_indices[-1] if moving_indices else n,
                  final_policy_reason=rows[-1]["policy"]["reason"],
                  maximum_steer_deg=max(abs(math.degrees(c["steering_rad"])) for c in commands),
                  cone_estimation=score_cone_ids(rows, cones),
                  initial_base_pose=poses[0],final_base_pose=poses[-1])
    if handover:
        report.update(trial_outcome=course_detail["outcome"], first_departure=course_detail["first_departure"])
    if single_row:
        report.update(single_row_sweep=sweep, first_departure=sweep["first_departure"])
    # Retain the original VO fields for consumers of historical stereo-only runs.
    if odometry_mode=="vo":
        for key in ("backend","valid_deltas","intervals","final_position_error_m","final_yaw_error_deg","max_position_error_m"):
            report["vo_"+key] = metrics[key]
    if trial:
        score_speed_trial(report, rows, recorded, fps, course, projection, cruise, adaptive)
    if timing_evidence is not None:
        report["command_timing"] = timing_evidence
    (run/"verification.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
    return report


if __name__ == "__main__":
    evaluate(Path(sys.argv[1]), int(sys.argv[2]), int(sys.argv[3]), sys.argv[4])
