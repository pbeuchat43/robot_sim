# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Scene, spawn and evaluation lookup for the surveyed courses. No survey reaches Policy."""
from bisect import bisect_right
from functools import lru_cache
import gzip
import json
import math
from pathlib import Path
import sys

from recorded_schema import decode_record

from classroom_handover import COURSE_NAME as HANDOVER
from courses import COURSE_NAMES, SINGLE_ROW_COURSES, get_course

ROOT = Path(__file__).resolve().parents[1]
DESIGNS = ROOT / "scenarios/course_designs/long_irregular"
SURVEY = DESIGNS / "surveys.json.gz"
sys.path.insert(0, str(DESIGNS))
from stress_series import fixtures

VARIABLE_S = tuple(k for k,(kind,_) in fixtures.ALL_COURSES.items() if kind=="s")
SPLIT_REJOIN = tuple(k for k,(kind,_) in fixtures.ALL_COURSES.items() if kind=="split")
SHUTTLE = tuple(k for k,(kind,_) in fixtures.ALL_COURSES.items() if kind=="shuttle")
DESIGN_COURSES = (*VARIABLE_S, *SPLIT_REJOIN, *SHUTTLE)
DRIVE_COURSES = (*COURSE_NAMES, *SINGLE_ROW_COURSES, *DESIGN_COURSES, HANDOVER)
CONE_LAYOUTS = ("missing", "authored", "smooth-outer", "seeded-regular", "paired")
BASELINE_REVISION = "9f9c28a"

def drive_cone_layout(name, requested=None):
    """Choose a layout for a new drive. Archived lookups retain their original defaults."""
    if name == HANDOVER:
        if requested not in (None, "authored", "paired"):
            raise ValueError(f"{name} requires the paired or authored cone layout")
        return requested or "paired"
    if requested == "paired":
        raise ValueError(f"paired requires {HANDOVER}")
    if requested=="seeded-regular" and name!="double-turnaround-regular":
        raise ValueError("seeded-regular requires double-turnaround-regular")
    if name in SINGLE_ROW_COURSES:
        if requested not in (None, "authored"):
            raise ValueError(f"{name} uses its authored single-row placement")
        return "authored"
    if requested is None:
        return "smooth-outer" if name in SHUTTLE else "missing"
    return requested

@lru_cache(maxsize=2)
def archive(key="s"):
    with gzip.open(SURVEY, "rt") as stream:
        return json.load(stream)["courses"][key]

def course_archive(name, cone_layout="authored"):
    key, variant = fixtures.ALL_COURSES[name]
    survey = fixtures.archive(key) if name in fixtures.COURSES else fixtures.original()[key]
    if cone_layout == "seeded-regular":
        import seeded_regular
        return dict(geometry=survey["geometry"], placements={variant:seeded_regular.placement(name)})
    if cone_layout == "authored":
        return survey
    if cone_layout == "smooth-outer":
        import smooth_outer
        return dict(geometry=survey["geometry"], placements={variant:smooth_outer.placement(name)})
    if cone_layout != "missing":
        raise ValueError(f"Unknown cone layout {cone_layout}")
    from missing_layout import active_placement
    return dict(geometry=survey["geometry"], placements={variant:active_placement(name)})


def course_scene(name, cone_layout="authored"):
    if cone_layout == "seeded-regular":
        import seeded_regular
        return seeded_regular.scene_path(name)
    if cone_layout == "smooth-outer":
        import smooth_outer
        return smooth_outer.scene_path(name)
    if name not in DESIGN_COURSES:
        from courses import course_scene_path
        return course_scene_path(name, cone_layout)
    if cone_layout == "missing":
        return DESIGNS / "missing_cones" / f"{name}.usda"
    if cone_layout != "authored":
        raise ValueError(f"Unknown cone layout {cone_layout}")
    if name in fixtures.COURSES:
        return fixtures.scene_path(name)
    key, variant = fixtures.ORIGINAL_COURSES[name]
    return DESIGNS / fixtures.original()[key]["placements"][variant]["scene"]


def start_pose(name, station, lateral, heading_offset, mirror=False):
    if mirror and name not in SPLIT_REJOIN:
        raise ValueError("--mirror-course applies to a split/rejoin course")
    if name in SHUTTLE:
        return fixtures.shuttle_pose(name, station, lateral, heading_offset)
    if name not in DESIGN_COURSES:
        if station is not None:
            raise ValueError("--start-station-m applies to a surveyed design course")
        return 0., lateral, heading_offset
    geom = course_archive(name)["geometry"]
    if station is None:
        x, y, heading = geom["car"]
    else:
        samples = geom["rows"][0]["station_m"]
        if not math.isfinite(station) or not 0 <= station <= samples[-1]:
            raise ValueError(f"start station must be between 0 and {samples[-1]} m")
        i = min(len(samples)-2, bisect_right(samples,station)-1)
        if name in SPLIT_REJOIN:
            # The two legal paths already diverge near the fork. Spawn on their common midpoint.
            p,q = [tuple((a+b)/2 for a,b in zip(geom["paths"]["upper"][j],geom["paths"]["lower"][j])) for j in (i,i+1)]
        else:
            p,q = geom["paths"]["remembered"][i:i+2]
        f = (station-samples[i])/(samples[i+1]-samples[i])
        heading = math.atan2(q[1]-p[1],q[0]-p[0])
        x = p[0]+f*(q[0]-p[0])+.16*math.cos(heading)
        y = p[1]+f*(q[1]-p[1])+.16*math.sin(heading)
    if mirror:
        y,heading = -y,-heading
    return x-lateral*math.sin(heading), y+lateral*math.cos(heading), heading+heading_offset


class SReference:
    """Index the saved centreline and measured cone positions for offline scoring."""
    def __init__(self, name, cone_layout="authored"):
        from collections import defaultdict
        data = course_archive(name, cone_layout)
        geom = data["geometry"]
        path = geom["paths"]["remembered"]
        left = geom["rows"][0]
        self.segments = []
        self.cells = defaultdict(list)
        # 9 cm chords retain the supplied widths/stations and bound search work.
        indices = [*range(0,len(path)-1,4),len(path)-1]
        for i,j in zip(indices,indices[1:]):
            x,y = path[i]
            dx,dy = path[j][0]-x,path[j][1]-y
            seg = (x,y,dx,dy,dx*dx+dy*dy,left["station_m"][i],left["station_m"][j],
                   left["width_m"][i],left["width_m"][j])
            self.segments.append(seg)
            for cx in range(math.floor(min(x,x+dx))-1, math.floor(max(x,x+dx))+2):
                for cy in range(math.floor(min(y,y+dy))-1, math.floor(max(y,y+dy))+2):
                    self.cells[cx,cy].append(seg)
        placement = data["placements"][name.split("-")[-1]]
        self.cones = placement["cones"]
        self.left_row = [c["xy"] for c in sorted(placement.get("wall_cones", self.cones),key=lambda c:c["station_m"]) if c["row"].startswith("left ")]
        self.cone_cells = defaultdict(list)
        for c in self.cones:
            x,y = c["xy"]
            for cx in range(math.floor(x)-1,math.floor(x)+2):
                for cy in range(math.floor(y)-1,math.floor(y)+2):
                    self.cone_cells[cx,cy].append(c)

    def project(self,x,y):
        segments = self.cells.get((math.floor(x),math.floor(y)),self.segments)
        best = math.inf
        for ax,ay,dx,dy,ds2,s0,s1,w0,w1 in segments:
            rx,ry = x-ax,y-ay
            t = max(0., min(1., (dx*rx+dy*ry)/ds2))
            d2 = (rx-t*dx)**2+(ry-t*dy)**2
            if d2<best:
                best = d2
                result = s0+t*(s1-s0), (dx*ry-dy*rx)/math.sqrt(ds2), w0+t*(w1-w0)
        return result

    def cone_margin(self,x,y,heading):
        from cone_track import FLANGE_RADIUS_M
        cs,sn = math.cos(heading),math.sin(heading)
        cones = self.cone_cells.get((math.floor(x),math.floor(y))) or self.cones
        best = math.inf
        for cone in cones:
            a,b = cone["xy"]
            dx,dy = a-x,b-y
            along,across = dx*cs+dy*sn,dy*cs-dx*sn
            dist = math.hypot(max(0.,abs(along)-.28),max(0.,abs(across)-.145))-FLANGE_RADIUS_M
            best = min(best,dist)
        return best

    def left_row_distance(self, x, y):
        best = math.inf
        for (a,b),(c,d) in zip(self.left_row,self.left_row[1:]):
            dx,dy=c-a,d-b
            u=max(0.,min(1.,((x-a)*dx+(y-b)*dy)/(dx*dx+dy*dy)))
            best=min(best,math.hypot(x-a-u*dx,y-b-u*dy))
        return best

    def cross_row_gates(self, row):
        policy = row["policy"]
        if policy["path_mode"] != "bilateral_delaunay":
            return 0
        x,y,yaw = row["truth_xy_yaw"]
        cs,sn = math.cos(yaw),math.sin(yaw)
        sides = {}
        for cone_estimate in policy["cone_estimates"]:
            a,b = cone_estimate["xy"]
            tx,ty = x+a*cs-b*sn,y+a*sn+b*cs
            local = self.cone_cells.get((math.floor(tx),math.floor(ty)),())
            dist,side = min(((math.dist((tx,ty),c["xy"]),c["row"].split()[0]) for c in local),default=(math.inf,None))
            if dist<=.15:
                sides[cone_estimate["cone_id"]] = side
        return sum({sides.get(a),sides.get(b)} == {"left","right"} for a,b in policy["gate_cone_ids"])


def evaluate_variable_s(folder, expected, fps, name, *, rows=None, write_result=True):
    from collections import Counter
    from evaluate import audit_command_timing, check_odometry_inputs, follows_command, state_matches
    from verify_policy import validate_boundary_history, validate_decision
    import statistics

    folder = Path(folder)
    setup = decode_record((folder/"setup.json").read_text())
    cfg = setup["settings"]
    if rows is None:
        with (folder/"frames.jsonl").open() as log:
            rows = [decode_record(line) for line in log]
    if len(rows)<2:
        raise ValueError("Need two or more captured frames")
    survey = SReference(name, cfg.get("cone_layout","authored"))
    history = []
    min_cone, min_boundary = math.inf,math.inf
    modes, drive_modes = Counter(),Counter()
    single_offsets, widths_from_gates = [],[]
    first_motion = first_single = first_bilateral = None
    phase_stats = {"approach":[],"one_row":[],"both_rows_return":[]}
    cross_supported = 0
    first_physical_contact = None
    cross_start = None
    best_cross = dict(progress_m=0., start_station_m=None, end_station_m=None)
    realized_left_distance, commanded_in_gap = [], []
    first_stop = None
    stop_before_finish_zone = None
    for i,row in enumerate(rows):
        pose = row["truth_xy_yaw"]
        x,y,yaw = pose
        cs,sn = math.cos(yaw),math.sin(yaw)
        station,offset,width = survey.project(x-.16*cs,y-.16*sn)
        phase = "approach" if station<24 else "one_row" if station<55 else "both_rows_return"
        phase_stats[phase].append(offset)
        policy = row["policy"]
        mode = policy["path_mode"]
        moving = row["command"]["speed_m_per_s"]>0
        modes[mode]+=1
        cross = survey.cross_row_gates(row) if moving else 0
        if 29 <= station <= 49 and moving and mode == "single_boundary":
            realized_left_distance.append(survey.left_row_distance(x-.16*cs,y-.16*sn))
            commanded_in_gap.append(policy.get("boundary_offset_m",.6))
        if i and not moving and rows[i-1]["command"]["speed_m_per_s"]>0:
            stop = dict(sequence=row["sequence"],station_m=station,time_s=row["simulation_time_s"],
                        reason=policy["reason"] if row["input_fresh"] else "stale_or_missing_detector_frame")
            if first_stop is None: first_stop=stop
            if station<85.25 and stop_before_finish_zone is None: stop_before_finish_zone=stop
        if cross and station>=55 and first_single is not None:
            if cross_start is None: cross_start=station
            distance=station-cross_start
            if distance>best_cross["progress_m"]:
                best_cross=dict(progress_m=distance,start_station_m=cross_start,end_station_m=station)
        else:
            cross_start=None
        if moving:
            drive_modes[mode]+=1
            item = dict(sequence=row["sequence"],station_m=station,time_s=row["simulation_time_s"])
            if first_motion is None: first_motion=item
            if mode=="single_boundary":
                if first_single is None: first_single=item
                if policy.get("boundary_offset_m") is not None:
                    single_offsets.append(policy["boundary_offset_m"])
            if mode=="bilateral_delaunay" and policy.get("measured_width_m") is not None:
                widths_from_gates.append(policy["measured_width_m"])
            if cross and first_single and station>=49:
                cross_supported+=1
                if first_bilateral is None:
                    first_bilateral=dict(item,matched_real_cross_row_gates=cross)
        # Include between-capture poses for cone contact. At 30 Hz adjacent samples
        # are separated by at most 5 ms on the interpolated body trajectory.
        previous = rows[i-1]["truth_xy_yaw"] if i else pose
        count=math.ceil((row["simulation_time_s"]-rows[i-1]["simulation_time_s"])/.005-1e-8) if i else 1
        for step in range(1,count+1):
            u=step/count
            xx,yy=previous[0]+u*(x-previous[0]),previous[1]+u*(y-previous[1])
            yyaw=previous[2]+u*math.remainder(yaw-previous[2],math.tau)
            gap=survey.cone_margin(xx,yy,yyaw)
            min_cone=min(min_cone,gap)
            if gap<=0 and first_physical_contact is None:
                first_physical_contact=dict(sequence=row["sequence"],station_m=station,clearance_m=gap)
        # Check body corners and midpoints of its long edges at every acquisition.
        for a,b in ((-.28,-.145),(-.28,.145),(0.,-.145),(0.,.145),(.28,-.145),(.28,.145)):
            _,lat,w=survey.project(x+a*cs-b*sn,y+a*sn+b*cs)
            min_boundary=min(min_boundary,w/2-abs(lat))
        history.append(station)
    mode, speed, adaptive = cfg["odometry"],cfg["speed_m_per_s"],cfg["adaptive"]
    odom_ok, odom = check_odometry_inputs(rows,mode,fps,True,setup.get("imu_profile",{}),cfg["camera_model"],
                                            motion_filter_version=setup.get("motion_filter_version",0), pan_config=cfg,
                                            pan_truth_path=folder/"pan-truth.jsonl")
    schedule_ok, _ = audit_command_timing(rows,fps,cfg.get("command_delay_ms",0.))
    matched=sum(r["detector_matched"] for r in rows)
    fresh=sum(r["input_fresh"] for r in rows)
    valid=sum(r["vo"]["valid"] for r in rows[1:])
    invalid_decisions = [r["sequence"] for i,r in enumerate(rows) if not validate_decision(
        r,speed,adaptive,1/fps,mode,rows[i-1]["command"]["speed_m_per_s"] if i else 0.,
        policy_sha256=setup.get("policy_sha256"))]
    checks = dict(complete=len(rows)==expected and all(r["sequence"]==i for i,r in enumerate(rows,1)),
                  fresh_exact_detections=matched==fresh==len(rows),odometry_inputs=odom_ok,
                  valid_motion=mode=="off" or valid>=.90*(len(rows)-1), command_timing=schedule_ok,
                  motion_from_commands=state_matches(rows[0],cfg["plant"],0.,0.) and all(
                      follows_command(a,b,fps,cfg["plant"]) for a,b in zip(rows,rows[1:])),
                  steering_from_cones=not invalid_decisions,boundary_history=validate_boundary_history(rows,mode),
                  single_boundary_drive=first_single is not None,real_bilateral_reacquired=first_bilateral is not None,
                  reached_return_plus_3m=max(history)>=58., sustained_cross_row_drive_after_return=best_cross["progress_m"]>=3.,
                  positive_flange_clearance=min_cone>0.,
                  inside_nominal_lane=min_boundary>0.)
    def span(v):
        return [min(v),max(v)] if v else None
    report = dict(passed=all(checks.values()),course=name,checks=checks,frames=len(rows),exact_detector_results=matched,
                  fresh_results=fresh, odometry_mode=mode,valid_motion_increments=valid,
                  imu_registered_samples=odom.get("imu_registered_samples"),odometry_input_evidence=odom,
                  start_station_m=history[0], final_station_m=history[-1], furthest_station_m=max(history),
                  course_progress_m=history[-1]-history[0], physical_bilateral_frames_after_single=cross_supported,
                  first_drive=first_motion, first_single=first_single, first_reacquired_physical_bilateral=first_bilateral,
                  longest_continuous_cross_row_drive_after_55m=best_cross,
                  first_stop_after_driving=first_stop, first_stop_before_final_4m=stop_before_finish_zone,
                  one_row_29_to_49m=dict(driving_single_boundary_frames=len(realized_left_distance),
                    median_actual_rear_to_left_row_m=statistics.median(realized_left_distance) if realized_left_distance else None,
                    median_commanded_offset_m=statistics.median(commanded_in_gap) if commanded_in_gap else None),
                  path_mode_frames=dict(modes),driving_commands_by_mode=dict(drive_modes),minimum_body_to_flange_m=min_cone,
                  minimum_sampled_body_to_boundary_m=min_boundary, first_flange_contact=first_physical_contact,
                  single_boundary_offset_range_m=span(single_offsets),measured_gate_width_range_m=span(widths_from_gates),
                  invalid_decision_sequences=invalid_decisions, signed_lateral_error_by_phase={
                    k:dict(frames=len(v),mean_m=statistics.mean(v),rms_m=math.sqrt(statistics.mean(x*x for x in v))) if v
                    else dict(frames=0,mean_m=None,rms_m=None) for k,v in phase_stats.items()},
                  policy_sha256=setup["policy_sha256"], policy_version=cfg.get("policy_version","current"),
                  offset_mode=cfg.get("offset_mode","fixed"),camera_model=cfg["camera_model"])
    if write_result:
        (folder/"verification.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
    return report
