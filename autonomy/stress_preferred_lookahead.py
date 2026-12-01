#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Compare the fixed and adaptive controllers on matched geometric shuttle stress fixtures."""
import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from itertools import product
import json
from pathlib import Path
import sys

from _installed_policy import package_directory, policy_source
from policy_parameters import PARAMETER_FILE
from variable_s import DESIGNS, ROOT, course_archive

sys.path.insert(0, str(DESIGNS/'stress_series'))
from benchmark import drive, fixtures, shuttle_trial


def cases():
    for variant, direction in product(('j05', 'j08', 'j12'), ('east', 'west')):
        for offset in (-.15, 0., .15):
            yield variant, 'trunk', direction, offset
        for arm in (-.5, .5):
            yield variant, 'bulb', direction, arm
    for variant, direction in product(('gap3', 'gap4', 'gap6'), ('east', 'west')):
        yield variant, 'gap', direction, 0.


def run_trial(task):
    variant, start, direction, offset, adaptive = task
    course = course_archive('double-turnaround-'+variant, 'smooth-outer')
    result = shuttle_trial(variant, start, direction, offset, 'remembered', policy_source(),
                           course, adaptive=adaptive, diagnose_gap=start=='gap')
    hazard = result['first_hazard'] or {}
    return dict(variant=variant, start=start, direction=direction, start_offset_m=offset,
                mode='adaptive' if adaptive else 'fixed', outcome=result['outcome'], passed=bool(result['passed']),
                frames=result['frames'], travel_m=round(result['travel_m'], 5), terminal_policy_reason=result['reason'],
                completed_turns=result['completed_turns'],
                entered_major_gap_interval=result['rear_entered_gap_station_interval'],
                traversed_major_gap_interval=result['rear_traversed_gap_station_interval'],
                gap_trial_final_visible_rows=result['terminal_visible_rows'] if start=='gap' else None,
                gap_trial_first_stop=result['first_stop_after_motion'] if start=='gap' else None,
                cone_contact=hazard.get('cone_contact', False), row_contact=hazard.get('row_contact', False),
                touched_row=hazard.get('nearest_survey_row') if hazard.get('row_contact') else None,
                min_swept_flange_m=round(result['flange_clearance_m'], 6),
                min_swept_row_m=round(result['row_clearance_m'], 6))


def summarize(records):
    result = {}
    for kind, mode in product(('all', 'trunk', 'bulb', 'gap'), ('fixed', 'adaptive')):
        rows = [r for r in records if r['mode']==mode and (r['start']==kind or kind=='all')]
        result.setdefault(kind, {})[mode] = dict(
            runs=len(rows), passed=sum(r['passed'] for r in rows),
            outcomes=dict(sorted(Counter(r['outcome'] for r in rows).items())),
            cone_contacts=sum(r['cone_contact'] for r in rows), row_contacts=sum(r['row_contact'] for r in rows))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--jobs', type=int, choices=(1, 2, 3), default=2)
    opts = parser.parse_args()
    sources = [ROOT/'autonomy/plant.py', Path(__file__)]
    sources.extend([Path(drive.__file__), Path(fixtures.__file__), fixtures.SOURCE,
                    DESIGNS/'stress_series/benchmark.py', DESIGNS/'stress_series/shuttle.py',
                    DESIGNS/'missing_cones/manifest.json', DESIGNS/'missing_layout.py', DESIGNS/'smooth_outer.py'])
    inputs = {str(s.relative_to(ROOT)): s for s in sources}
    inputs.update({f'cone_policy/{s.name}': s for s in package_directory().glob('*.py')})
    inputs['policy_parameters.toml'] = PARAMETER_FILE
    hashes = {name: drive.digest(path) for name, path in inputs.items()}
    tasks = [(*case, adaptive) for case, adaptive in product(cases(), (False, True))]
    with ProcessPoolExecutor(max_workers=opts.jobs) as pool:
        records = list(pool.map(run_trial, tasks))
    if any(drive.digest(inputs[s]) != digest for s, digest in hashes.items()):
        raise RuntimeError('Study source changed during the sweep')
    layouts = {}
    for v in sorted({r['variant'] for r in records}):
        survey = course_archive('double-turnaround-'+v, 'smooth-outer')['placements'][v]['placement']
        layouts[v] = dict(jitter_half_range_m=survey['jitter_half_range_m'],
                          knock_range_m=survey['knock_range_m'], major_gap_m=survey['expanded_gap']['gap_m'],
                          regular_omissions=survey['isolated_omissions'], outer_arc_spacing_m=survey['outer_arc_spacing_m'])
    report = dict(method='Closed-loop CPU geometric test. Exact anonymous cone centers in a chassis-fixed forward fan, with 0.25 <= x <= 4 m and |y| <= x. Exact relative ego-motion. Both modes start from rest, use a 1 m/s cruise ceiling and remembered-width row offset. The plant limits acceleration, braking, steering rate and lateral acceleration. Camera pan, images, detector noise and VIO noise are absent.',
                  control_hz=1/drive.DT, plant_hz=drive.SUBSTEPS_PER_S,
                  criteria='Trunk requires a legal return at both ends and a return to the starting pose. Bulb requires a legal return via the opposite arm onto the trunk. Gap requires traversing the missing interval and reaching 2 m past it. A pass also requires positive swept margins to every surveyed cone flange and row. Piecewise surveyed row segments include the intended curve through the major gap. Contact and crossing are scored independently at the first sampled hazard, which terminates the trial. A stopped trial has stayed stopped for three seconds.',
                  layouts=layouts, summary=summarize(records), sources_sha256=hashes, records=records)
    opts.output.parent.mkdir(parents=True, exist_ok=True)
    opts.output.write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')
    print(json.dumps(report['summary'], indent=2))


if __name__ == '__main__':
    main()
