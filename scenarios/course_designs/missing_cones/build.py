# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Regenerate the three short-course overlays and check their composed USD stages (OpenUSD Python)."""
import hashlib
import json
import math
from pathlib import Path
import sys

from pxr import Usd

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2] / 'autonomy'))
from cone_omissions import omission_indices, write_overlay

# Numeric suffixes of the actual source prims in physical row order.
# Source IDs themselves were assigned by sorting XY, not by following the course.
ROWS = {
    'variable_width_s': {
        'left': [1,2,4,6,8,10,12,14,17,19,22,23,24,25,26,27,28,29,30,31,32,33,34,35,36,37,38,39,40,42,43,45,47,49,51],
        'right entry': [3,5,7,9,11,13,15,16,18,20,21],
        'right exit': [41,44,46,48,50,52,53],
    },
    'split_rejoin': {
        'left outer': [2,4,6,7,10,12,13,15,18,20,23,27,30,32,36,39,41,44,48,50,52,55,57,58,61,63,64,67],
        'right outer': [1,3,5,8,9,11,14,16,17,21,24,26,29,33,35,38,42,45,47,51,53,54,56,59,60,62,65,66],
        'divider': [19,22,25,28,31,34,37,40,43,46,49],
    },
    'double_turnaround': {
        'outer circuit': [36,38,40,42,44,46,48,50,52,55,58,61,64,67,71,75,78,80,82,81,79,77,72,70,66,62,59,56,53,51,49,
                          47,45,43,41,39,37,35,33,31,28,25,22,19,16,12,8,5,3,1,2,4,6,11,13,17,21,24,27,30,32,34],
        'west stem': [29,26,23,20,18], 'west divider loop': [18,15,10,7,9,14],
        'east stem': [54,57,60,63,65], 'east divider loop': [65,68,73,76,74,69],
    },
}
CLOSED = {'outer circuit','west divider loop','east divider loop'}
LANDMARKS = {
    'variable_width_s': {'last pair before one-sided section':[22,21], 'first pair after one-sided section':[40,41]},
    'split_rejoin': {'fork divider tip and adjacent outer cones':[19,20,21], 'rejoin divider tip and adjacent outer cones':[49,48,47]},
    'double_turnaround': {'trunk-to-bulb joins':[35,36,47,48], 'central spawn gate':[41,42],
                          'outside turnaround apex pairs':[1,2,81,82], 'divider tips, stem junctions and island apices':[29,18,7,54,65,76]},
}


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def cone_prims(stage):
    return {int(p.GetName()[4:]):p for p in stage.GetPrimAtPath('/World/Cones').GetChildren()}


def build(name, rows):
    base = HERE.parent / (name + '.usda')
    overlay = HERE / (name + '-gapped.usda')
    original = Usd.Stage.Open(str(base))
    cones = cone_prims(original)
    xy = {i:tuple(p.GetAttribute('xformOp:translate').Get())[:2] for i,p in cones.items()}
    assert set(cones) == set().union(*rows.values())
    landmarks = LANDMARKS[name]
    protected_ids = set().union(*landmarks.values())
    selected, metadata = set(), {}
    for row, ids in rows.items():
        closed = row in CLOSED
        # Prevent matching holes at the same gate. Use the source survey's perpendicular
        # paired stations on the S, which can differ substantially in world X on bends.
        avoid = set()
        if name=='variable_width_s' and row.startswith('right'):
            left = rows['left'][:len(ids)] if row=='right entry' else rows['left'][-len(ids):]
            avoid.update(i for i,p in enumerate(left) if p in selected)
        else:
            for previous in selected:
                x,y = xy[previous]
                avoid.update(i for i,p in enumerate(ids) if abs(xy[p][0]-x)<.35 and abs(xy[p][1]-y)<=2.2)
        protected = {i for i,p in enumerate(ids) if p in protected_ids}
        if not closed:
            protected.update([0,1,len(ids)-2,len(ids)-1])
        seed = f'short-isolated-v1/{name}/{row}'
        omitted = omission_indices(len(ids), seed, protected=protected, avoid=avoid, closed=closed)
        if row=='outer circuit':
            # Opposite sides of this single closed row may have the same station.
            # Protect one side of a two-sided hole and repeat with the same seed.
            while True:
                conflicts = {j for k,i in enumerate(omitted) for j in omitted[k+1:]
                             if abs(xy[ids[i]][0]-xy[ids[j]][0])<1e-6 and xy[ids[i]][1]*xy[ids[j]][1]<0}
                if not conflicts:
                    break
                protected.update(conflicts)
                omitted = omission_indices(len(ids),seed,protected=protected,avoid=avoid,closed=True)
        gaps = [b-a for a,b in zip(omitted,omitted[1:])]
        if closed and omitted:
            gaps.append(len(ids)+omitted[0]-omitted[-1])
        assert all(g>=5 for g in gaps) and not protected.intersection(omitted)
        removed = [ids[i] for i in omitted]
        selected.update(removed)
        steps = list(zip(ids,ids[1:])) + ([(ids[-1],ids[0])] if closed else [])
        assert all(0 < math.dist(xy[a],xy[b]) < 1 for a,b in steps)
        metadata[row] = dict(source_ids=ids, closed=closed, protected_ids=sorted(ids[i] for i in protected),
                             seed=seed, removed_indices=list(omitted), removed_ids=removed, spacings_in_source_cones=gaps)
    assert not selected.intersection(protected_ids)
    write_overlay(overlay,base,[f'Cone{i:03d}' for i in sorted(selected)])
    composed = Usd.Stage.Open(str(overlay))
    assert not composed.GetCompositionErrors()
    retained = cone_prims(composed)
    assert retained.keys()==cones.keys()-selected
    for i,prim in retained.items():
        original_cone = cones[i]
        assert prim.IsInstance() and prim.GetMetadata('references')==original_cone.GetMetadata('references')
        assert prim.GetAttribute('xformOp:translate').Get()==cones[i].GetAttribute('xformOp:translate').Get()
    for i in selected:
        assert not composed.GetPrimAtPath(cones[i].GetPath()).IsActive()
    for path in ('/World/Robot','/World/Surface','/World/Overview','/World/Floor'):
        assert composed.GetPrimAtPath(path).IsActive()
        for attr in original.GetPrimAtPath(path).GetAttributes():
            assert composed.GetPrimAtPath(path).GetAttribute(attr.GetName()).Get()==attr.Get()
    return dict(base='../'+base.name,base_sha256=digest(base),overlay=overlay.name,overlay_sha256=digest(overlay),
                source_count=len(cones),removed_count=len(selected),retained_count=len(retained),landmarks=landmarks,rows=metadata)


if __name__=='__main__':
    result = dict(schema=1,generator_sha256=digest(Path(__file__)),
                  omission_helper_sha256=digest(HERE.parents[2]/'autonomy/cone_omissions.py'),
                  regenerate='Run build.py with OpenUSD Python bindings to regenerate and verify all three overlays.',
                  source_topology='Open the base stage to restore all authored cones. Outer joins on the S and split remain explicit. The shuttle outer circuit and each divider island close across their final-to-first edge.',
                  index_convention='Source ID 1 means /World/Cones/Cone001. Removed row indices are zero-based. A protected stem junction belongs to its stem and divider loop.',
                  courses={name:build(name, rows) for name,rows in ROWS.items()})
    (HERE/'manifest.json').write_text(json.dumps(result,indent=2)+'\n')
