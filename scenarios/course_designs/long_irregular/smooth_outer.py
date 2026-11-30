# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Replace the two outer semicircles of a missing-cone shuttle with evenly spaced cones."""
from functools import lru_cache
from itertools import pairwise
import math

from missing_layout import active_placement
from stress_series import fixtures

COURSE = 'double-turnaround-j08'
CONES_PER_QUADRANT = 7


def scene_path(name):
    if name not in fixtures.ALL_COURSES or fixtures.ALL_COURSES[name][0] != 'shuttle':
        raise ValueError("smooth-outer requires a double-turnaround course")
    return fixtures.HERE / f'{name}-smooth-outer.usda'


SCENE = scene_path(COURSE)


@lru_cache(maxsize=None)
def placement(name=COURSE):
    scene = scene_path(name)
    base = active_placement(name)
    geometry = fixtures.original()['shuttle']['geometry']
    radius = geometry['dimensions_m']['outer_bulb_radius']
    quadrant = math.pi * radius / 2
    # The surveyed rows run west nose -> east nose. Each contributes a quarter
    # circle at either end; their end-to-end seams complete the semicircles.
    lengths = {r['name']: sum(math.dist(a, b) for a, b in pairwise(r['points']))
               for r in geometry['rows'] if r['name'] in ('left outer', 'right outer')}
    # Early surveys identify a cone by its array index. Gap fixtures retain
    # explicit source IDs across removals from that original array.
    old_walls = [r if 'source_index' in r else dict(r, source_index=i)
                 for i, r in enumerate(base['wall_cones'])]
    old_ids = {r['source_index'] for r in old_walls if r['row'] in lengths
               and min(r['station_m'], lengths[r['row']] - r['station_m']) <= quadrant}
    next_source = max(r['source_index'] for r in old_walls) + 1
    new = []
    marks = geometry['landmarks']
    for row, length in lengths.items():
        index = max(r['index'] for r in old_walls if r['row'] == row) + 1
        for end in ('west', 'east'):
            mouth, center = marks[end + '_mouth'], marks[end + '_center']
            axis = [(x-y)/math.dist(center, mouth) for x, y in zip(center, mouth)]
            side = 1 if (row == 'left outer') == (end == 'east') else -1
            for i in range(CONES_PER_QUADRANT):
                # Half a spacing at each tip avoids putting two cones on the seam.
                theta = (i + .5) * math.pi / (2*CONES_PER_QUADRANT)
                c, s = math.cos(theta), side * math.sin(theta)
                normal = [c*axis[0] - s*axis[1], c*axis[1] + s*axis[0]]
                xy = [x + radius*n for x, n in zip(center, normal)]
                station = radius*theta if end == 'west' else length-radius*theta
                new.append(dict(row=row, index=index, source_index=next_source, class_id='blue_cone',
                                nominal=xy, xy=xy, normal=normal, station_m=station,
                                density='uniform outer arc', jitter_m=0., knock_m=0., long_gap_before=False,
                                width_m=geometry['dimensions_m']['bulb_passage_width']))
                next_source += 1
                index += 1

    def replaced(records):
        # Preserve the order used by the surveyed-wall scorer, including its seam.
        result = []
        for row in dict.fromkeys(r['row'] for r in records):
            if row not in lengths:
                result.extend(r for r in records if r['row'] == row)
                continue
            kept = [r for r in records if r['row'] == row and r['source_index'] not in old_ids]
            ordered = sorted(kept + [r for r in new if r['row'] == row], key=lambda r: r['station_m'])
            previous = None
            for r in ordered:
                station = r['station_m']
                result.append(dict(r, gap_before_m=None if previous is None else station-previous))
                previous = station
        return result

    cones = replaced(base['cones'])
    walls = replaced(old_walls)
    # Original clean/regular/stress summaries include row counts and nearest
    # pairs measured before replacement. Retain them as source measurements.
    inherited = base['placement']
    if 'rows' in inherited:
        inherited = dict(source_placement=inherited)
    metadata = dict(inherited, outer_arc_radius_m=radius,
                    outer_arc_spacing_m=quadrant/CONES_PER_QUADRANT,
                    new_arc_cones=len(new), replaced_active_cones=sum(r['source_index'] in old_ids for r in base['cones']),
                    isolated_omissions=len(walls)-len(cones),
                    knocked_cone_count=sum(bool(r['knock_m']) for r in cones))
    return dict(base, scene=str(scene.relative_to(fixtures.HERE.parent)), cones=cones,
                wall_cones=walls, placement=metadata)


def build(name=COURSE):
    active = {r['source_index'] for r in active_placement(name)['cones']}
    records = {r['source_index']: r for r in placement(name)['cones']}
    layer = ['#usda 1.0', '(', '    defaultPrim = "World"', '    metersPerUnit = 1', '    upAxis = "Z"',
             f'    subLayers = [@../missing_cones/{name}.usda@]', ')', '',
             'over "World"', '{', '    over "Cones"', '    {']
    for ident in sorted(active-records.keys()):
        layer.append(f'        over "Cone{ident+1:03d}" (active = false) {{}}')
    for ident in sorted(records.keys()-active):
        x, y = records[ident]['xy']
        layer.extend([f'        def Xform "Cone{ident+1:03d}" (', '            instanceable = true',
                      '            prepend references = @../../../../models/blue_cone.usda@', '        )', '        {',
                      f'            double3 xformOp:translate = ({x:.12f}, {y:.12f}, 0)',
                      '            uniform token[] xformOpOrder = ["xformOp:translate"]', '        }'])
    scene_path(name).write_text('\n'.join([*layer, '    }', '}', '']))


if __name__ == '__main__':
    for name, (key, variant) in fixtures.ALL_COURSES.items():
        if key == 'shuttle':
            build(name)
