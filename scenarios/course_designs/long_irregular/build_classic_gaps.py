"""Build the isolated cone omissions for the original five driving scenes."""
import hashlib
import json
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[3]
sys.path.extend([str(ROOT/"autonomy"), str(ROOT/"perception")])
from cone_omissions import omission_indices, write_overlay
from cone_track import CONES, RADIUS_M
from courses import COURSE_NAMES, course_scene_path, get_course, legacy_layout_manifest_path


def build():
    courses = {}
    for course_no, name in enumerate(COURSE_NAMES):
        if name == "bend":
            cones = CONES
            station = {c.id:RADIUS_M*math.atan2(c.x, RADIUS_M-c.y) for c in cones}
            closed, length = False, None
        else:
            course = get_course(name)
            cones = course.cones
            station = {c.id:c.station_m for c in cones}
            closed, length = course.closed, course.length_m
        omitted, gaps = [], []
        for index, side in enumerate(("left","right")):
            row = [c for c in cones if c.side == side]
            def gap(i):
                start, end = station[row[(i-1) % len(row)].id], station[row[(i+1) % len(row)].id]
                if closed and start > end:
                    end += length
                return start, end
            # Discourage overlapping gaps on the opposing boundary, including across a lap seam.
            avoid = set()
            for i in range(len(row)):
                a,b = gap(i)
                shifts = (-length,0,length) if closed else (0,)
                if any(a < y+s and b > x+s for x,y in gaps for s in shifts):
                    avoid.add(i)
            selected = omission_indices(len(row), 29471+course_no*100+index, avoid=avoid, closed=closed)
            for i in selected:
                a,b = gap(i)
                omitted.append(dict(id=row[i].id, side=side, original_index=i,
                                    station_m=station[row[i].id], gap_centerline_m=b-a))
            gaps.extend(gap(i) for i in selected)
        source = course_scene_path(name)
        overlay = course_scene_path(name, "missing")
        write_overlay(overlay, source, [entry["id"] for entry in omitted])
        courses[name] = dict(original_count=len(cones), retained_count=len(cones)-len(omitted),
                             source_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
                             overlay_sha256=hashlib.sha256(overlay.read_bytes()).hexdigest(),
                             omissions=omitted)
    legacy_layout_manifest_path().write_text(json.dumps(dict(courses=courses),indent=2)+"\n")


if __name__ == "__main__":
    build()
