#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Run matched Isaac drives varying only the pursuit-preview camera radius within each case."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import itertools
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import tomllib

from recorded_schema import current_profile_bytes, decode_record

from policy_parameters import DEFAULT_FILE, PROFILE_ENV
from run_pan_trials import CASES as PAN_CASES
from run_uturn_lookahead import STATIONS
from variable_s import ROOT


RADII = (.5, 1., 1.5)
SINGLE_ROWS = ('single-row-left', 'single-row-right', 'single-row-irregular')
# Course, rear-axle start station, lateral offset, boundary-offset mode, captures, extra CLI flags.
CASES = {
    **{end: ('double-turnaround-j08', station, 0., 'remembered', 820, ['--cone-layout', 'smooth-outer'])
       for end, station in STATIONS.items()},
    'bend': ('bend', None, .14, 'remembered', 225, ['--cone-layout', 'missing']),
    'fork': PAN_CASES['fork'],
    'transition': PAN_CASES['one-row'],
    **{name: (name, None, 0., 'remembered', 650, ['--cone-layout', 'authored']) for name in SINGLE_ROWS},
}


def arguments(case):
    course, station, lateral_offset, offset_mode, frames, flags = CASES[case]
    args = ['autonomy/run.py', '--course', course, '--frames', str(frames),
            '--initial-y-m', str(lateral_offset), '--offset-mode', offset_mode,
            '--pan-rule', 'pursuit-preview', '--camera-model', 'd455', '--odometry', 'vio',
            '--vio-motion', 'screened', '--plant', 'limited', '--no-adaptive',
            '--fps', '30', '--speed-m-per-s', '1', '--timeout', '600']
    if station is not None:
        args.extend(['--start-station-m', str(station)])
    if case in ('transition', 'fork'):
        args.extend(['--cone-layout', 'missing'])
    return [*args, *flags]


def profile_at_radius(radius):
    text, count = re.subn(r'(?m)^pursuit_preview_radius_m\s*=\s*[\d.]+',
                          f'pursuit_preview_radius_m = {radius:.1f}', DEFAULT_FILE.read_text())
    if count != 1 or tomllib.loads(text)['pursuit']['lookahead_m'] != 1.:
        raise ValueError('Study requires one camera radius entry and 1.0 m wheel/planner lookahead')
    return text


def trial(output, case, radius, domain):
    stem = f'{case}-{radius:.1f}'
    metadata = output / (stem+'.json')
    args = arguments(case)
    profile = output / (stem+'.toml')
    wanted = profile_at_radius(radius)
    if metadata.exists():
        saved = decode_record(metadata.read_text())
        saved_profile = (ROOT / saved['run'] / 'policy_parameters.toml').read_bytes()
        if saved['arguments'] != args or current_profile_bytes(saved_profile) != wanted.encode():
            raise ValueError(f'Different trial already archived at {metadata}. Choose a new output directory.')
        return
    profile.write_text(wanted)
    logfile = output / (stem+'.log')
    env = dict(os.environ, **{PROFILE_ENV:str(profile), 'ROS_DOMAIN_ID':str(domain)})
    print(f'Starting {stem}', flush=True)
    with logfile.open('w') as log:
        run = subprocess.run([sys.executable, *args], cwd=ROOT, env=env, stdout=log, stderr=subprocess.STDOUT)
    folder_line = next((s for s in logfile.read_text().splitlines() if s.startswith('Run directory: ')), None)
    if not folder_line:
        raise RuntimeError(f'No Isaac run directory recorded; see {logfile}')
    folder = Path(folder_line.removeprefix('Run directory: '))
    report_file = folder/'verification.json'
    if not report_file.is_file():
        raise RuntimeError(f'No verification report for {stem}; see {logfile} and {folder}')
    report = decode_record(report_file.read_text())
    section = report.get('course_completion') or {}
    captures = section.get('recorded_frames', report.get('frames'))
    if run.returncode not in (0,1) or report.get('error') or captures != CASES[case][4]:
        raise RuntimeError(f'Incomplete {stem}; see {report_file} and {logfile}')
    if (folder/'policy_parameters.toml').read_bytes() != profile.read_bytes():
        raise RuntimeError(f'Wrong profile for {stem}; see {folder}')
    result = dict(case=case, camera_radius_m=radius, course=CASES[case][0],
                  run=str(folder.relative_to(ROOT)), arguments=args)
    tmp = metadata.with_suffix('.tmp')
    tmp.write_text(json.dumps(result, indent=2)+'\n')
    tmp.replace(metadata)
    print(f'Recorded {stem} in {folder.name}', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--cases', nargs='+', choices=CASES, default=list(CASES))
    parser.add_argument('--radii', type=float, nargs='+', choices=RADII, default=RADII)
    parser.add_argument('--jobs', type=int, choices=(1,2), default=2)
    parser.add_argument('--domain', type=int, default=82)
    opts = parser.parse_args()
    output = opts.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    tasks = list(itertools.product(dict.fromkeys(opts.radii), dict.fromkeys(opts.cases)))

    def lane(index):
        for radius, case in tasks[index::opts.jobs]:
            trial(output, case, radius, opts.domain+index)

    with ThreadPoolExecutor(opts.jobs) as pool:
        list(pool.map(lane, range(opts.jobs)))


if __name__ == '__main__':
    main()
