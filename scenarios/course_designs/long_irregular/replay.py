"""Replay the clean, regular and stress cone surveys against the current policy.

Run with a Python environment containing NumPy and SciPy. Each input is a
perfect, unlabeled cone observation. Motion follows the stored survey even
when the policy stops or selects a different branch.
"""
import argparse
from collections import Counter
import gzip
import hashlib
import json
import math
from pathlib import Path
import sys

import numpy as np
from scipy.interpolate import CubicSpline

HERE = Path(__file__).resolve().parent
AUTONOMY = Path(__file__).resolve().parents[3] / 'autonomy'
DT = 0.1
SPEED = 1.0
ROUTES = {'s': 'remembered', 'split': 'upper', 'shuttle': 'shuttle'}
LEVELS = ('clean', 'regular', 'stress')


def reference_poses(path, closed):
    """Sample the rear-axle path at 1 m/s and convert poses to the body origin."""
    points = np.asarray(path, dtype=float)
    station = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]
    if closed:
        points[-1] = points[0]
    curve = CubicSpline(station, points, bc_type='periodic' if closed else 'not-a-knot')
    last = station[-1] if closed else station[-1] - 4.0
    stations = (DT * SPEED) * np.arange(math.floor(last / (DT * SPEED)) + 1)
    tangent = curve(stations, 1)
    yaw = np.arctan2(tangent[:, 1], tangent[:, 0])
    dirs = np.column_stack((np.cos(yaw), np.sin(yaw)))
    return stations, curve(stations) + 0.16 * dirs, yaw, dirs


def replay(policy_class, cones, base, yaw, dirs):
    policy = policy_class(speed_m_per_s=SPEED, adaptive=False)
    modes = Counter()
    for i, position in enumerate(base):
        c, s = dirs[i]
        local = (cones - position) @ np.array([[c, -s], [s, c]])
        x, y = local.T
        observed = local[(x >= 0.25) & (x <= 4.0) & (np.abs(y) <= x)]
        delta = [0.0, 0.0, 0.0]
        if i:
            cp, sp = dirs[i-1]
            dx, dy = position - base[i-1]
            delta = [cp*dx + sp*dy, -sp*dx + cp*dy, math.remainder(yaw[i] - yaw[i-1], math.tau)]
        reply = policy.step(delta, observed, DT)
        mode = reply['path_mode'] if reply['state'] == 'driving' else 'stopped'
        modes[mode] += 1
    return {'frames': len(base), 'supported': len(base) - modes['stopped'], 'modes': dict(modes)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, help='Write counts to a new JSON file')
    args = parser.parse_args()
    if args.output and args.output.exists():
        parser.error(f'Output already exists: {args.output}')
    sys.path.insert(0, str(AUTONOMY))
    from _installed_policy import policy_source
    from policy import Policy

    with gzip.open(HERE / 'surveys.json.gz', 'rt', encoding='utf-8') as file:
        courses = json.load(file)['courses']
    results = {'policy_sha256': hashlib.sha256(policy_source().read_bytes()).hexdigest(), 'courses': {}}
    print('Course   Placement  Targets / frames    S cold restart at 28 m')
    for course, route_name in ROUTES.items():
        survey = courses[course]
        stations, base, yaw, dirs = reference_poses(survey['geometry']['paths'][route_name], closed=(course == 'shuttle'))
        results['courses'][course] = {}
        for level in LEVELS:
            cones = np.asarray([c['xy'] for c in survey['placements'][level]['cones']], dtype=float)
            main_result = replay(Policy, cones, base, yaw, dirs)
            result = {'main': main_result}
            cold_text = ''
            if course == 's':
                keep = (stations >= 28.0 - 1e-9) & (stations <= 50.0 + 1e-9)
                cold = replay(Policy, cones, base[keep], yaw[keep], dirs[keep])
                result['cold_restart'] = cold
                cold_text = f"{cold['supported']}/{cold['frames']}"
            results['courses'][course][level] = result
            count = f"{main_result['supported']}/{main_result['frames']}"
            print(f'{course:<9}{level:<11}{count:<20}{cold_text}', flush=True)
    if args.output:
        with args.output.open('x', encoding='utf-8') as file:
            json.dump(results, file, indent=2)
            file.write('\n')


if __name__ == '__main__':
    main()
