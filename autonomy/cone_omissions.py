"""Choose isolated gaps in ordered boundary rows and author portable USD overrides."""
import os
from pathlib import Path
import random


def omission_indices(count, seed, *, protected=(), avoid=(), closed=False):
    """Select zero-based source indices. Keep endpoints and explicitly protected cones.

    Prefer spacings of 5–10 original cones, including around a closed seam. Within
    those limits prefer sites away from the opposing row's gaps. Protected sites
    can force a longer interval. Random targets break up otherwise regular gaps.
    """
    if count < 6:
        return ()
    kept = set(protected)
    if not closed:
        kept.update((0, 1, count-2, count-1))
    sites = [i for i in range(count) if i not in kept]
    if not sites:
        return ()
    avoid = set(avoid)
    rng = random.Random(seed)
    targets = [rng.randint(5, 10) for _ in range(count)]
    first_target, last_target = rng.randint(2, 7), rng.randint(2, 7)

    def gap_cost(length, target, maximum=10):
        # Prioritize the spacing limit, then opposed gaps, then the seeded pattern.
        return (max(0, length-maximum), 0, (length-target)**2)

    def add(a, b):
        return tuple(x+y for x,y in zip(a,b))

    best = None
    for start in [s for s in sites if s <= max(9, sites[0])]:
        # Each entry contains the best remaining score and the following omission.
        # Bound the successor search except when a protected stretch forces a skip.
        suffix = {}
        for n in range(len(sites)-1, -1, -1):
            i = sites[n]
            if i < start:
                break
            tail = count-i+start if closed else count-1-i
            choices = []
            if not closed or tail >= 5:
                choices.append((gap_cost(tail, targets[i] if closed else last_target), None))
            for j in sites[n+1:]:
                if j-i < 5 or j not in suffix:
                    continue
                choices.append((add(gap_cost(j-i, targets[i]),suffix[j][0]),j))
                if j-i > 10:
                    break
            if choices:
                score, next_site = min(choices, key=lambda x:x[0])
                suffix[i] = add(score,(0,int(i in avoid),0)), next_site
        if start not in suffix:
            continue
        score = add(suffix[start][0], (0,0,(start-first_target)**2))
        if best is None or score < best[0]:
            selected = []
            i = start
            while i is not None:
                selected.append(i)
                i = suffix[i][1]
            best = score, tuple(selected)
    return best[1] if best else ()


def write_overlay(path, base, prim_names):
    """Disable original cone instances with stronger USD opinions. Keep source IDs."""
    path, base = Path(path), Path(base)
    rel = os.path.relpath(base, path.parent)
    lines = ['#usda 1.0', '(', '    defaultPrim = "World"', '    metersPerUnit = 1',
             '    upAxis = "Z"', f'    subLayers = [@{rel}@]', ')', '',
             'over "World"', '{', '    over "Cones"', '    {']
    for name in prim_names:
        if not name.isidentifier():
            raise ValueError(f"Invalid cone prim name {name!r}")
        lines.append(f'        over "{name}" (active = false) {{}}')
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text('\n'.join([*lines,'    }','}','']))
