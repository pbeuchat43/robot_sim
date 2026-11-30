# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Build physical omission overlays without changing authored or historical surveys."""
from collections import defaultdict
from functools import lru_cache
import hashlib
import json
import math
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
AUTONOMY = HERE.parents[2] / 'autonomy'
MANIFEST = HERE / 'missing_cones/manifest.json'
sys.path.insert(0, str(AUTONOMY))
from stress_series import fixtures


def authored(name):
    key, variant = fixtures.ALL_COURSES[name]
    survey = fixtures.archive(key) if name in fixtures.COURSES else fixtures.original()[key]
    return survey['placements'][variant]


@lru_cache(maxsize=1)
def manifest():
    return json.loads(MANIFEST.read_text())


@lru_cache(maxsize=27)
def active_placement(name):
    base = authored(name)
    row_data = manifest()['courses'][name]['rows']
    removed = {i for row in row_data.values() for i in row['removed_source_indices']}
    retained = []
    previous = {}
    for i, c in enumerate(base['cones']):
        source_id = c.get('source_index', i)
        if source_id in removed:
            continue
        row = c['row']
        gap = c['station_m'] - previous[row] if row in previous else None
        retained.append(dict(c, source_index=source_id, gap_before_m=gap))
        previous[row] = c['station_m']
    return dict(base, scene=f'missing_cones/{name}.usda', cones=retained, wall_cones=base['cones'],
                placement=dict(base['placement'], isolated_omissions=len(removed),
                               knocked_cone_count=sum(bool(c['knock_m']) for c in retained)))


def select(name):
    from cone_omissions import omission_indices
    key, variant = fixtures.ALL_COURSES[name]
    seed_family = variant if variant in ('clean', 'regular') else 'stress'
    rows = defaultdict(list)
    for i, record in enumerate(authored(name)['cones']):
        rows[record['row']].append((record.get('source_index', i),record))
    result = {}
    other_rows = []
    for label, row in rows.items():
        seed = f'long-isolated-v1/{key}/{seed_family}/{label}'
        protected = set()
        avoid = set()
        for i, (_, r) in enumerate(row):
            if r['long_gap_before']:
                protected.update((i-1,i))
            # Use nominal positions so lateral-jitter tests share exactly the same mask.
            # Opposing sides can have unequal densities; compare route station when available.
            for other in other_rows:
                if 'route_station_m' in r and 'route_station_m' in other:
                    conflict = abs(r['route_station_m']-other['route_station_m']) < .38
                else:
                    conflict = math.dist(r['nominal'],other['nominal']) < 1.7
                if conflict:
                    avoid.add(i)
                    break
        omit = omission_indices(len(row), seed, protected=protected, avoid=avoid)
        other_rows.extend(row[i][1] for i in omit)
        result[label] = dict(seed=seed, authored_count=len(row), removed_row_indices=list(omit),
                             removed_source_indices=[row[i][0] for i in omit])
    return result


def build():
    from cone_omissions import write_overlay
    from variable_s import course_scene
    MANIFEST.parent.mkdir(exist_ok=True)
    data = dict(schema=1, source='surveys.json.gz', survey_sha256=hashlib.sha256(fixtures.SOURCE.read_bytes()).hexdigest(),
                index_convention='Zero-based row ordinals in the selected authored fixture; source index i maps to Cone{i+1:03d}.',
                courses={})
    for name in fixtures.ALL_COURSES:
        rows = select(name)
        base = course_scene(name)
        overlay = course_scene(name,'missing')
        ids = sorted(i for r in rows.values() for i in r['removed_source_indices'])
        write_overlay(overlay, base, [f'Cone{i+1:03d}' for i in ids])
        data['courses'][name] = dict(base=str(base.relative_to(HERE)), base_sha256=hashlib.sha256(base.read_bytes()).hexdigest(),
                                     overlay_sha256=hashlib.sha256(overlay.read_bytes()).hexdigest(),
                                     removed=len(ids), rows=rows)
    MANIFEST.write_text(json.dumps(data, indent=2)+'\n')
    manifest.cache_clear()
    active_placement.cache_clear()


if __name__ == '__main__':
    build()
