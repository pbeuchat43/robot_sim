# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Second regular shuttle placement for the path-continuation experiment, seed 6104."""
import argparse
from bisect import bisect_right
from functools import lru_cache
from itertools import accumulate, pairwise
import hashlib
import json
import math
import random

from smooth_outer import placement as smooth_placement
from stress_series import fixtures
from cone_omissions import omission_indices

COURSE = "double-turnaround-regular"
SEED = 6104
SCENE = fixtures.HERE / f"double-turnaround-seed-{SEED}.usda"


def scene_path(name):
    if name != COURSE:
        raise ValueError(f"seeded-regular is available for {COURSE}")
    return SCENE


def row_cones(row, arcs, profile):
    label = row["name"]
    rng = random.Random(f"regular/{SEED}/{label}")
    points = row["points"]
    stations = list(accumulate((math.dist(a,b) for a,b in pairwise(points)),initial=0.))
    length = stations[-1]
    lo,hi = profile[row["density"]]
    start = max((c["station_m"] for c in arcs if c["station_m"]<length/2),default=0.)
    end = min((c["station_m"] for c in arcs if c["station_m"]>length/2),default=length)
    s = start + (rng.uniform(lo,hi) if arcs else rng.uniform(.1,lo))
    gap_trigger = rng.uniform(.30,.70)*length if arcs else math.inf
    marks = []
    large = False
    while s < end - (.45*lo if arcs else .07):
        marks.append((s,large))
        large = s >= gap_trigger
        if large:
            gap_trigger = math.inf
        s += rng.uniform(*(profile["long"] if large else (lo,hi)))
    knocks = {}
    if arcs:
        i = rng.randrange(len(marks)//4,3*len(marks)//4)
        for j in range(i,i+rng.randint(1,3)):
            knocks[j] = rng.choice((-1.,1.))*rng.uniform(*profile["knock"])
    result = [dict(c) for c in arcs]
    for i,(s,large) in enumerate(marks):
        k = bisect_right(stations,s)-1
        a,b = points[k:k+2]
        h = stations[k+1]-stations[k]
        u = (s-stations[k])/h
        nominal = [x+u*(y-x) for x,y in zip(a,b)]
        normal = [(a[1]-b[1])/h,(b[0]-a[0])/h]
        jitter = rng.uniform(-profile["jitter"],profile["jitter"])
        knock = knocks.get(i,0.)
        xy = [v+(jitter+knock)*n for v,n in zip(nominal,normal)]
        widths = row["width_m"]
        result.append(dict(row=label,class_id="blue_cone",density=row["density"],station_m=s,nominal=nominal,
                           normal=normal,xy=xy,jitter_m=jitter,knock_m=knock,long_gap_before=large,
                           width_m=widths[k]+u*(widths[k+1]-widths[k])))
    return sorted(result,key=lambda c:c["station_m"])


@lru_cache(maxsize=1)
def placement(name):
    scene = scene_path(name)
    survey = fixtures.original()["shuttle"]
    profile = survey["placements"]["regular"]["placement"]["profile"]
    fixed_arcs = [c for c in smooth_placement(name)["cones"] if c["density"]=="uniform outer arc"]
    physical,walls,previous_holes = [],[],[]
    for row in survey["geometry"]["rows"]:
        label = row["name"]
        cones = row_cones(row,[c for c in fixed_arcs if c["row"]==label],profile)
        protected = {i for i,c in enumerate(cones) if c["density"]=="uniform outer arc" or c["knock_m"]}
        for i,c in enumerate(cones):
            if c["long_gap_before"]:
                protected.update((i-1,i))
        avoid = {i for i,c in enumerate(cones) if any(math.dist(c["nominal"],q)<1.7 for q in previous_holes)}
        omitted = set(omission_indices(len(cones),f"holes/{SEED}/{label}",protected=protected,avoid=avoid))
        previous_holes.extend(cones[i]["nominal"] for i in sorted(omitted))
        prior_kept = None
        for i,c in enumerate(cones):
            station = c["station_m"]
            entry = dict(c,index=i,source_index=len(walls),
                         gap_before_m=None if i==0 else station-cones[i-1]["station_m"])
            walls.append(entry)
            if i not in omitted:
                physical.append(dict(entry,gap_before_m=None if prior_kept is None else station-prior_kept))
                prior_kept = station
    return dict(scene=str(scene.relative_to(fixtures.HERE.parent)),seed=SEED,severity="regular",
                wall_cones=walls,cones=physical,placement=dict(profile=profile,new_arc_cones=len(fixed_arcs),
                    isolated_omissions=len(walls)-len(physical),knocked_cone_count=sum(bool(c["knock_m"]) for c in physical)))


def build():
    data = placement(COURSE)
    base = fixtures.original()["shuttle"]["placements"]["regular"]
    physical = {c["source_index"]:c for c in data["cones"]}
    layer = ["#usda 1.0","(","    defaultPrim = \"World\"","    metersPerUnit = 1","    upAxis = \"Z\"",
             f'    subLayers = [@../{base["scene"]}@]',")","","over \"World\"","{","    over \"Cones\"","    {"]
    for i in range(max(len(data["wall_cones"]),len(base["cones"]))):
        name = f"Cone{i+1:03d}"
        if i not in physical:
            if i<len(base["cones"]):
                layer.append(f'        over "{name}" (active = false) {{}}')
            continue
        x,y = physical[i]["xy"]
        if i<len(base["cones"]):
            layer.append(f'        over "{name}"')
        else:
            layer.extend([f'        def Xform "{name}" (',"            instanceable = true",
                          "            prepend references = @../../../../models/blue_cone.usda@","        )"])
        layer.extend(["        {",f"            double3 xformOp:translate = ({x:.12f}, {y:.12f}, 0)",
                      '            uniform token[] xformOpOrder = ["xformOp:translate"]',"        }"])
    SCENE.write_text("\n".join([*layer,"    }","}",""]))


def check_route():
    from scipy.spatial import cKDTree
    from stress_series.geometry_check import check_path
    p = placement(COURSE)
    record = fixtures.original()["shuttle"]["geometry"]["paths"]["shuttle"]
    cones = p["cones"]
    return dict(seed=SEED,physical_cones=len(cones),parameters=p["placement"],
                scene_sha256=hashlib.sha256(SCENE.read_bytes()).hexdigest(),
                surveyed_route=check_path(record,{"actual":cKDTree([c["xy"] for c in cones])},cones))


if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check-route",action="store_true",help="score the prescribed route and print JSON")
    if parser.parse_args().check_route:
        print(json.dumps(check_route(),indent=2,allow_nan=False))
    else:
        build()
