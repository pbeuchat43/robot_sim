#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Surveyed metre-scale cone courses. Station increases forward; positive lateral offset is left.

The centerline samples use equal centerline arc-length steps of at most 25 mm. A closed
centerline repeats its first (x,y) exactly at the end. Boundary cone stations are
sampled independently on the actual offset arcs, including the circular seam.
"""
import argparse
from dataclasses import dataclass
from functools import lru_cache
import json
import math
import os
from pathlib import Path
import random

import classroom_handover

ROOT = Path(__file__).resolve().parents[1]
SCENARIOS = ROOT / "scenarios"
WIDTH_M = 1.20
TECHNICAL_SEEDS = (72839, 190121)
SEEDS = {"s-bend": (49639, 81233), "circuit": (60103, 97367),
         "technical": TECHNICAL_SEEDS, "technical-scaled": TECHNICAL_SEEDS}
COURSE_NAMES = ("bend", *SEEDS)
SINGLE_ROW_COURSES = ("single-row-left", "single-row-right", "single-row-irregular")
MISSING_LAYOUT_DIR = SCENARIOS / "course_designs/long_irregular/missing_cones/legacy"


def legacy_layout_manifest_path():
    return MISSING_LAYOUT_DIR / "manifest.json"


@lru_cache(maxsize=len(COURSE_NAMES))
def legacy_missing_cones(name):
    """Original prim names omitted from the physical fixture and the evaluation survey."""
    data = json.loads(legacy_layout_manifest_path().read_text())
    return tuple(c["id"] for c in data["courses"][name]["omissions"])


def course_scene_path(name, cone_layout="authored"):
    if name == classroom_handover.COURSE_NAME:
        return classroom_handover.scene_path(cone_layout)
    if name in SINGLE_ROW_COURSES:
        if cone_layout != "authored":
            raise ValueError(f"{name} uses its authored single-row placement")
        return SCENARIOS / f"blue_cone_{name.replace('-', '_')}.usda"
    if name not in COURSE_NAMES or cone_layout not in ("authored", "missing"):
        raise ValueError(f"Unknown course/layout {name!r} {cone_layout!r}")
    if cone_layout == "missing":
        return MISSING_LAYOUT_DIR / f"{name}.usda"
    stem = "track" if name == "bend" else name.replace("-", "_")
    return SCENARIOS / f"blue_cone_{stem}.usda"


def surface_path(name):
    prefix = name.replace("-", "_") if name in ("technical", "technical-scaled") else "cone"
    return SCENARIOS / f"{prefix}_course_floor.usdc"


@dataclass(frozen=True)
class Cone:
    id: str
    side: str
    x: float
    y: float
    station_m: float
    boundary_station_m: float


@dataclass(frozen=True)
class Segment:
    length: float
    curvature: float
    x: float
    y: float
    yaw: float

    def at(self, travel):
        turn = self.curvature * travel
        half = turn / 2
        chord = travel * (math.sin(half)/half if half else 1)
        return (self.x + chord * math.cos(self.yaw + half),
                self.y + chord * math.sin(self.yaw + half), self.yaw + turn)


def arc(radius, degrees):
    return abs(radius * math.radians(degrees)), math.copysign(1/radius, degrees)


def segments(spec):
    pose = (0., 0., 0.)
    result = []
    for length, curvature in spec:
        segment = Segment(length, curvature, *pose)
        result.append(segment)
        pose = segment.at(length)
    return tuple(result)


def pose_at(parts, station):
    for part in parts:
        if station <= part.length:
            return part.at(station)
        station -= part.length
    return parts[-1].at(parts[-1].length)


def boundary_location(parts, lateral, boundary_station):
    """Invert metric station on an offset curve: ds_offset = (1 - offset * curvature) ds."""
    center_station = 0.
    for part in parts:
        scale = 1 - lateral * part.curvature
        length = scale * part.length
        if boundary_station <= length:
            x, y, yaw = part.at(boundary_station / scale)
            return x - lateral*math.sin(yaw), y + lateral*math.cos(yaw), center_station + boundary_station/scale
        center_station += part.length
        boundary_station -= length
    raise ValueError("Boundary station exceeds the course")


def cone_stations(rng, length, closed):
    if not closed:
        stations = []
        s = rng.uniform(0, .50)
        while s < length:
            stations.append(s)
            s += rng.uniform(.5, 1.)
        return stations
    # Conditional rejection leaves all accepted gaps within the sampling interval.
    # A free, independent phase prevents the seam from putting a cone on a gate.
    count = round(length / .75)
    while True:
        gaps = [rng.uniform(.5, 1.) for _ in range(count - 1)]
        if .5 <= length - sum(gaps) <= 1.:
            break
    phase = rng.uniform(0, length)
    stations = [phase]
    for gap in gaps:
        stations.append((stations[-1] + gap) % length)
    return sorted(stations)


@dataclass(frozen=True)
class Course:
    name: str
    segments: tuple[Segment, ...]
    cones: tuple[Cone, ...]
    centerline: tuple[tuple[float, float], ...]
    closed: bool
    length_m: float
    completion_station_m: float
    scene_path: Path | None

    def pose(self, station):
        """Return x, y and tangent yaw in radians, wrapped on a circuit and clamped on an open course."""
        s = station % self.length_m if self.closed else min(max(station, 0.), self.length_m)
        return pose_at(self.segments, s)


def technical_circuit():
    """Trace the folded diagonal, inner return and lower chicane with tangent arcs."""
    inner = (arc(1.15, 135), (6.60, 0.), arc(1.20, 180), (1.50, 0.), arc(1.18, -135),
             (.50, 0.), arc(2.40, -90), (5.25, 0.), arc(1.65, -135), (5.50, 0.),
             arc(1.15, 135), (1.55, 0.), arc(1.18, 90), (.45, 0.),
             arc(1.06, -180), (.45, 0.), arc(1.16, 180))
    outer_start, outer_end = arc(3.00, 90), arc(3.40, 90)
    # Without the long straights, the endpoint displacement tells us exactly
    # how much northward and westward travel will close the circuit.
    last = segments((outer_start, outer_end, *inner))[-1]
    dx, dy, _ = last.at(last.length)
    half_straight = 3.55
    return ((half_straight, 0.), outer_start, (-dy, 0.), outer_end,
            (dx + 2*half_straight, 0.), *inner, (half_straight, 0.))


def single_row_spec(name):
    if name == "single-row-irregular":
        return ((1.70, 0.), arc(2.90, -43), (.80, 0.), arc(2.15, 81),
                (.85, 0.), arc(3.10, -55), (3.50, 0.))
    turn = 1 if name == "single-row-left" else -1
    return ((2., 0.), arc(2.40, turn*52), (.70, 0.), arc(2.80, -turn*82),
            (.45, 0.), arc(2.80, turn*36), (3.50, 0.))


def single_row_cones(name, parts):
    """Place a single physical row, measured in metres along its nominal offset arc."""
    from cone_omissions import omission_indices

    side = "left" if name == "single-row-left" else "right"
    lateral = WIDTH_M/2 if side == "left" else -WIDTH_M/2
    length = sum(p.length * (1 - lateral*p.curvature) for p in parts)
    irregular = name == "single-row-irregular"
    seed = 47629 if irregular else 87123
    rng = random.Random(seed)
    station = .18
    cones = []
    while station < length:
        x, y, center_station = boundary_location(parts, lateral, station)
        if irregular:
            yaw = pose_at(parts, center_station)[2]
            jitter = rng.uniform(-.085, .085)
            x, y = x-jitter*math.sin(yaw), y+jitter*math.cos(yaw)
        cones.append(Cone(f"{side[0].upper()}{len(cones)+1:02}", side, x, y, center_station, station))
        station += rng.uniform(.50, 1.15) if irregular else rng.uniform(.65, .80)
    omitted = set(omission_indices(len(cones), seed))
    return [cone for i, cone in enumerate(cones) if i not in omitted]


@lru_cache(maxsize=2*len(SEEDS)+len(SINGLE_ROW_COURSES))
def get_course(name, cone_layout="authored"):
    if name == classroom_handover.COURSE_NAME:
        return classroom_handover.load_course(cone_layout)
    if name in SINGLE_ROW_COURSES:
        spec = single_row_spec(name)
        closed = False
    elif name == "s-bend":
        spec = ((2., 0.), arc(2.35, 55), (.80, 0.), arc(3.20, -92), (4.50, 0.))
        closed = False
    elif name == "circuit":
        half = ((2., 0.), arc(3.2, 30), arc(2.1, -30), (.8, 0.),
                arc(2.45, 90), (.6, 0.), arc(3.55, 90))
        # The half ends facing west; its 180-degree rotated copy closes both position and tangent.
        spec = half + half
        closed = True
    elif name in ("technical", "technical-scaled"):
        spec = technical_circuit()
        if name == "technical-scaled":
            # Preserve each turn angle while scaling the centerline about the start gate.
            spec = tuple((length * 1.75, curvature / 1.75) for length, curvature in spec)
        closed = True
    else:
        raise ValueError(f"Unknown surveyed course {name!r}")
    scene = course_scene_path(name, cone_layout)
    omitted = legacy_missing_cones(name) if cone_layout == "missing" else ()
    return survey_from_segments(name, spec, closed, SEEDS.get(name, ()), scene, omitted)


def survey_from_segments(name, spec, closed, row_seeds, scene=None, omitted=()):
    """Sample a tangent-continuous route and independently mark its two metric boundaries."""
    parts = segments(spec)
    length = sum(p.length for p in parts)
    bins = math.ceil(length / .025)
    line = [pose_at(parts, length*i/bins)[:2] for i in range(bins + 1)]
    if closed:
        line[-1] = line[0]
    cones = single_row_cones(name, parts) if name in SINGLE_ROW_COURSES else []
    for side, lateral, seed in zip(("left", "right"), (WIDTH_M/2, -WIDTH_M/2), row_seeds):
        boundary_length = sum(p.length * (1 - lateral*p.curvature) for p in parts)
        stations = cone_stations(random.Random(seed), boundary_length, closed)
        for i, boundary_station in enumerate(stations, 1):
            x, y, station = boundary_location(parts, lateral, boundary_station)
            cones.append(Cone(f"{side[0].upper()}{i:02}", side, x, y, station, boundary_station))
    completion = length if closed else length - spec[-1][0] + 1.
    if omitted:
        omitted = set(omitted)
        cones = [c for c in cones if c.id not in omitted]
    return Course(name, parts, tuple(cones), tuple(line), closed, length, completion, scene)


def surface_bounds(courses):
    points = [p for course in courses for p in course.cones]
    return (math.floor(min(p.x for p in points)) - 4, math.ceil(max(p.x for p in points)) + 4,
            math.floor(min(p.y for p in points)) - 4, math.ceil(max(p.y for p in points)) + 4)


def export_surface(courses, path):
    from pxr import Usd, UsdGeom
    from render_drive import textured_floor

    surface = Usd.Stage.CreateNew(str(path))
    surface.SetDefaultPrim(UsdGeom.Xform.Define(surface, "/World").GetPrim())
    UsdGeom.SetStageUpAxis(surface, "Z")
    UsdGeom.SetStageMetersPerUnit(surface, 1.)
    textured_floor(surface, surface_bounds(courses))
    surface.GetRootLayer().Save()


def export_assets(names=(*SEEDS, *SINGLE_ROW_COURSES)):
    """Export selected scenes and their world-fixed surfaces using portable references."""
    courses = [get_course(name) for name in names]
    for path in dict.fromkeys(surface_path(c.name) for c in courses if c.name in SEEDS):
        # Preserve the extent and seeded material features of the shared original floor.
        members = [get_course(name) for name in SEEDS if surface_path(name) == path]
        export_surface(members, path)
    for course in courses:
        export_course_scene(course, course.scene_path, surface_path(course.name), SEEDS.get(course.name, ()))


def export_course_scene(course, scene_path, floor_path, row_seeds):
    """Author a portable Isaac scene from the exact same surveyed cones used for driving."""
    from pxr import Gf, Sdf, Usd, UsdGeom

    legacy = Usd.Stage.Open(str(SCENARIOS / "blue_cone_track.usda"))
    stage = Usd.Stage.CreateNew(str(scene_path))
    UsdGeom.SetStageUpAxis(stage, "Z")
    UsdGeom.SetStageMetersPerUnit(stage, 1.)
    world = UsdGeom.Xform.Define(stage, "/World").GetPrim()
    stage.SetDefaultPrim(world)
    world.GetReferences().AddReference(os.path.relpath(floor_path, scene_path.parent))
    for prim in ("Floor", "Looks", "Fill", "Key"):
        path = "/World/" + prim
        Sdf.CopySpec(legacy.GetRootLayer(), path, stage.GetRootLayer(), path)
    if course.name == "technical-scaled" or course.scene_path is None:
        # Cover the whole circuit when its extent differs from the original floor slab.
        xmin, xmax, ymin, ymax = surface_bounds([course])
        floor = stage.GetPrimAtPath("/World/Floor")
        floor.GetAttribute("xformOp:scale").Set(Gf.Vec3f(xmax-xmin, ymax-ymin, .1))
        floor.GetAttribute("xformOp:translate").Set(Gf.Vec3d((xmin+xmax)/2, (ymin+ymax)/2, -.05))
    robot = UsdGeom.Xform.Define(stage, "/World/Robot").GetPrim()
    robot.GetReferences().AddReference(os.path.relpath(ROOT / "models/slash_campus.usda", scene_path.parent))
    UsdGeom.Scope.Define(stage, "/World/Cones")
    for cone in course.cones:
        item = UsdGeom.Xform.Define(stage, "/World/Cones/" + cone.id)
        item.AddTranslateOp().Set(Gf.Vec3d(cone.x, cone.y, 0))
        prim = item.GetPrim()
        prim.GetReferences().AddReference(os.path.relpath(ROOT / "models/blue_cone.usda", scene_path.parent))
        prim.SetInstanceable(True)
        prim.CreateAttribute("survey:side", Sdf.ValueTypeNames.Token).Set(cone.side)
        prim.CreateAttribute("survey:stationM", Sdf.ValueTypeNames.Double).Set(cone.station_m)
        prim.CreateAttribute("survey:boundaryStationM", Sdf.ValueTypeNames.Double).Set(cone.boundary_station_m)

    xs = [p.x for p in course.cones]
    ys = [p.y for p in course.cones]
    mid = Gf.Vec3d((min(xs)+max(xs))/2, (min(ys)+max(ys))/2, .03)
    height = max(1.25*(max(xs)-min(xs)), 2.05*(max(ys)-min(ys)))
    eye = mid + Gf.Vec3d(0, -.30*height, height)
    overview = UsdGeom.Camera.Define(stage, "/World/Overview")
    overview.CreateFocalLengthAttr(.36)
    overview.CreateHorizontalApertureAttr(.36)
    overview.CreateVerticalApertureAttr(.2025)
    overview.CreateClippingRangeAttr(Gf.Vec2f(.05, 100))
    overview.AddTransformOp().Set(Gf.Matrix4d().SetLookAt(eye, mid, Gf.Vec3d(0, 0, 1)).GetInverse())
    metadata = dict(
        cameraSettings={"boundCamera": "/World/Overview"}, courseName=course.name,
        closed=course.closed, centerlineLengthM=course.length_m, completionStationM=course.completion_station_m)
    if course.name in SINGLE_ROW_COURSES:
        metadata.update(physicalRow=course.cones[0].side, nominalOffsetM=WIDTH_M/2)
    else:
        left_seed, right_seed = row_seeds
        metadata.update(laneWidthM=WIDTH_M, leftBoundarySeed=left_seed, rightBoundarySeed=right_seed)
    stage.GetRootLayer().customLayerData = metadata
    stage.GetRootLayer().Save()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Export surveyed course scenes and their aggregate floor layers.")
    names = (*SEEDS, *SINGLE_ROW_COURSES)
    parser.add_argument("--course", choices=names, action="append", help="export selected course (default: all)")
    export_assets(parser.parse_args().course or names)
