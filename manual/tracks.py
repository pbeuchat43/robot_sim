# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Manual driving surveys shared by the map, pace car and Isaac scene."""
from functools import lru_cache
import math
import os
from pathlib import Path
import random
import re
import sys
from tempfile import TemporaryDirectory

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "autonomy"))
from courses import WIDTH_M, export_course_scene, export_surface, get_course, survey_from_segments

MANUAL_COURSES = ("technical-scaled", "technical", "circuit", "s-bend")
CONE_ROWS = ("both", "left", "right")


def course_id(value):
    if value in MANUAL_COURSES:
        return value
    if isinstance(value, str) and re.fullmatch(r"random-[0-9]+", value):
        return "random-" + (value[7:].lstrip("0") or "0")
    raise ValueError(f"Choose {', '.join(MANUAL_COURSES)} or random-<seed>")


def row_seeds(name):
    rng = random.Random(name + "/cones")
    return rng.randrange(2**31), rng.randrange(2**31)


def rounded_circuit(name):
    """Fillet a radial polygon and put the grid halfway along its longest straight."""
    rng = random.Random(name)
    count = rng.randint(7, 12)
    vertices = []
    for i in range(count):
        bearing = math.tau * (i + rng.uniform(-.18, .18)) / count
        distance = rng.uniform(7., 14.)
        vertices.append((distance*math.cos(bearing), distance*math.sin(bearing)))
    if rng.choice((False, True)):
        vertices.reverse()

    edges = [(b[0]-a[0], b[1]-a[1]) for a, b in zip(vertices, vertices[1:] + vertices[:1])]
    lengths = [math.hypot(*edge) for edge in edges]
    headings = [math.atan2(y, x) for x, y in edges]
    trims, radii, turns = [], [], []
    for i in range(count):
        turn = math.remainder(headings[i] - headings[i-1], math.tau)
        tangent = math.tan(abs(turn)/2)
        radius = rng.uniform(1.7, 4.)
        # Both corners together may use at most 70% of their common edge.
        trim = min(radius*tangent, .35*min(lengths[i-1], lengths[i]))
        turns.append(turn)
        trims.append(trim)
        radii.append(trim/tangent if tangent else radius)
    straights = [length - trims[i] - trims[(i+1) % count] for i, length in enumerate(lengths)]
    start = straights.index(max(straights))
    # Uniform scaling preserves closure and keeps both the turns and start grid driveable.
    scale = max(1., 1.65/min(radii), 4.4/straights[start])
    half_grid = (.5 * scale * straights[start], 0.)
    spec = [half_grid]
    for step in range(1, count + 1):
        i = (start + step) % count
        if turns[i]:
            radius = scale * radii[i]
            spec.append((radius*abs(turns[i]), math.copysign(1/radius, turns[i])))
        if i != start:
            spec.append((scale*straights[i], 0.))
    return (*spec, half_grid)


@lru_cache(maxsize=12)
def get_track(name):
    name = course_id(name)
    if name in MANUAL_COURSES:
        return get_course(name)
    return survey_from_segments(name, rounded_circuit(name), True, row_seeds(name))


def cones_for_rows(road, cone_rows):
    """Return the surveyed physical cones on the chosen side of forward travel."""
    if cone_rows not in CONE_ROWS:
        raise ValueError(f"Choose cone rows from {', '.join(CONE_ROWS)}")
    if cone_rows == "both":
        return road.cones
    return tuple(cone for cone in road.cones if cone.side == cone_rows)


def _two_sided_scene(road, folder):
    if road.scene_path is not None:
        return road.scene_path
    destination = folder / road.name
    scene = destination / "course.usda"
    if not scene.is_file():
        # Sibling directories keep the authored relative asset paths valid at
        # the final location. A failed export leaves this seed available to retry.
        with TemporaryDirectory(dir=folder, prefix=".course-") as tmp:
            staging = Path(tmp)
            floor = staging / "course-floor.usdc"
            export_surface([road], floor)
            export_course_scene(road, staging / scene.name, floor, row_seeds(road.name))
            staging.rename(destination)
    return scene


def scene_for_drive(name, folder, cone_rows="both"):
    """Compose a one-sided course by deactivating just the omitted cone instances."""
    road = get_track(name)
    selected = cones_for_rows(road, cone_rows)
    base = _two_sided_scene(road, folder)
    if cone_rows == "both":
        return base
    scene = folder / f"{road.name}-{cone_rows}.usda"
    if not scene.is_file():
        from pxr import Sdf

        source = Sdf.Layer.FindOrOpen(str(base))
        overlay = Sdf.Layer.CreateAnonymous("cone-rows.usda")
        overlay.subLayerPaths = [os.path.relpath(base, folder)]
        overlay.defaultPrim = source.defaultPrim
        for key in ("upAxis", "metersPerUnit"):
            overlay.pseudoRoot.SetInfo(key, source.pseudoRoot.GetInfo(key))
        overlay.customLayerData = dict(source.customLayerData, coneRows=cone_rows)
        visible = {c.id for c in selected}
        for cone in road.cones:
            if cone.id not in visible:
                Sdf.CreatePrimInLayer(overlay, f"/World/Cones/{cone.id}").active = False
        with TemporaryDirectory(dir=folder, prefix=".course-") as tmp:
            staged = Path(tmp) / scene.name
            if not overlay.Export(str(staged)):
                raise OSError(f"Could not export {scene.name}")
            staged.replace(scene)
    return scene


@lru_cache(maxsize=8)
def _track_background(name, size, extra_bounds, cone_rows):
    from PIL import Image, ImageDraw

    road = get_track(name)
    width, height = size
    xs = [c.x for c in road.cones]
    ys = [c.y for c in road.cones]
    if extra_bounds:
        x, y = extra_bounds
        xs.append(x)
        ys.append(y)
    xmin, xmax, ymin, ymax = min(xs), max(xs), min(ys), max(ys)
    pad = min(26, width/10, height/10)
    scale = min((width-2*pad)/(xmax-xmin), (height-2*pad)/(ymax-ymin))
    ox = .5*(width - scale*(xmin+xmax))
    oy = .5*(height + scale*(ymin+ymax))
    background = Image.new("RGB", size, "#101b23")
    pen = ImageDraw.Draw(background)
    # The centerline, cone points and chassis all use this world-to-pixel transform.
    line = [(ox+scale*x, oy-scale*y) for x,y in road.centerline]
    pen.line(line, fill="#52636d", width=max(3, round(scale*WIDTH_M)+2), joint="curve")
    pen.line(line, fill="#34454f", width=max(1, round(scale*WIDTH_M)), joint="curve")
    for cone in cones_for_rows(road, cone_rows):
        u, v = ox+scale*cone.x, oy-scale*cone.y
        r = max(1.6, .043*scale)
        pen.ellipse((u-r,v-r,u+r,v+r), fill="#63bcf2")
    pen.line((ox, oy-.6*scale, ox, oy+.6*scale), fill="#eff4f5", width=2)
    return background, ox, oy, scale


def draw_track(course, pose, size=(640,480), cone_rows="both"):
    """Draw the surveyed world and a heading marker at (x_m, y_m, yaw_rad)."""
    from PIL import ImageDraw

    background, ox, oy, scale = _track_background(course, size, None, cone_rows)
    if pose is None:
        return background.copy()
    x, y, yaw = pose
    u, v = ox+scale*x, oy-scale*y
    if not (12 <= u <= size[0]-12 and 12 <= v <= size[1]-12):
        # Expand the map in 5 m steps when the driver leaves the course.
        bound = tuple(math.copysign(math.ceil(abs(z)/5)*5, z) for z in (x, y))
        background, ox, oy, scale = _track_background(course, size, bound, cone_rows)
        u, v = ox+scale*x, oy-scale*y
    image = background.copy()
    c, s = math.cos(yaw), math.sin(yaw)
    marker = [(u+c*f-s*l, v-s*f-c*l) for f,l in ((12,0),(-7,6),(-4,0),(-7,-6))]
    ImageDraw.Draw(image).polygon(marker, fill="#ffb95a", outline="#fff3de")
    return image
