#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Launch matched fixed and adaptive speed/lookahead drives with a shared 1 m camera preview."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
import itertools
import json
import os
from pathlib import Path
import subprocess
import sys
import tomllib

from recorded_schema import decode_record

from _installed_policy import policy_source
from policy_parameters import DEFAULT_FILE, PROFILE_ENV
from run_camera_preview_study import CASES as CAMERA_CASES, arguments as camera_arguments
from variable_s import ROOT


CASES = (*CAMERA_CASES, 'fork-gap3', 'fork-gap3-approach', 'full-s-gap3', 's-gap3-approach', 's-gap3-extended', 'round-trip', 'circuit-2mps')
MODES = ('fixed', 'adaptive')


def arguments(case, mode):
    if case == 'circuit-2mps':
        args = camera_arguments('bend')
        for key, value in [('--course', 'circuit'), ('--initial-y-m', '0'), ('--speed-m-per-s', '2'), ('--frames', '1900')]:
            args[args.index(key)+1] = value
    elif case == 'round-trip':
        args = camera_arguments('east')
        for key, value in [('--start-station-m', '0'), ('--frames', '4500')]:
            args[args.index(key)+1] = value
    elif case in ('fork-gap3', 'fork-gap3-approach', 'full-s-gap3', 's-gap3-approach', 's-gap3-extended'):
        fork = case.startswith('fork-')
        args = camera_arguments('fork' if fork else 'transition')
        args[args.index('--course')+1] = 'split-rejoin-gap3' if fork else 'variable-s-gap3'
        if case == 'fork-gap3-approach':
            args[args.index('--start-station-m')+1] = '8'
            args[args.index('--frames')+1] = '1500'
        if case in ('s-gap3-approach','s-gap3-extended'):
            args[args.index('--start-station-m')+1] = '59'
            args[args.index('--frames')+1] = '900' if case=='s-gap3-extended' else '460'
        if case == 'full-s-gap3':
            for key, value in [('--start-station-m', '0'), ('--frames', '3050')]:
                args[args.index(key)+1] = value
    else:
        args = camera_arguments(case)
    if mode == 'adaptive':
        args[args.index('--no-adaptive')] = '--adaptive'
    return args


def trial(output, case, mode, repeat, domain, profile):
    stem = f'{case}-{mode}-{repeat}'
    manifest = output/f'{stem}.json'
    args = arguments(case, mode)
    course = args[args.index('--course')+1]
    profile_digest = hashlib.sha256(profile.read_bytes()).hexdigest()
    policy_digest = hashlib.sha256(policy_source().read_bytes()).hexdigest()
    if manifest.exists():
        previous = decode_record(manifest.read_text())
        setup = decode_record((ROOT/previous['run']/'setup.json').read_text())
        if (previous['arguments'] != args or setup['policy_parameters_sha256'] != profile_digest or
                setup['policy_sha256'] != policy_digest):
            raise ValueError(f'Existing {manifest} used different arguments or policy. Use another output folder.')
        return
    log = output/f'{stem}.log'
    def logged_folder():
        if log.is_file():
            with log.open() as stream:
                for line in stream:
                    if line.startswith('Run directory: '):
                        return Path(line.strip().removeprefix('Run directory: '))
        return None

    folder = logged_folder()
    returncode = None
    if folder and (folder/'verification.json').exists():
        # An interrupted batch may finish and verify a child before writing its manifest.
        # Reconstruct only when the archived launch settings reproduce the expected arguments.
        cfg = decode_record((folder/'setup.json').read_text())['settings']
        for i, arg in enumerate(args):
            if arg.startswith('--'):
                if arg in ('--no-adaptive', '--adaptive', '--mirror-course'):
                    key = arg.removeprefix('--').removeprefix('no-').replace('-','_')
                    matches = cfg.get(key) is (arg != '--no-adaptive')
                else:
                    key = arg.removeprefix('--').replace('-','_')
                    value = cfg.get(key)
                    matches = value is not None and value == type(value)(args[i+1])
                if not matches:
                    raise ValueError(f'Saved {folder} differs on {arg}. Use a new output folder.')
        print(f'Recovering verified {stem} in {folder.name}', flush=True)
    else:
        print(f'Starting {stem}', flush=True)
        env = {**os.environ, 'ROS_DOMAIN_ID': str(domain), PROFILE_ENV: str(profile)}
        with log.open('w') as stream:
            returncode = subprocess.run([sys.executable, *args], cwd=ROOT, env=env,
                                        stdout=stream, stderr=subprocess.STDOUT).returncode
        folder = logged_folder()
        if folder is None:
            raise RuntimeError(f'Isaac did not create a recording for {stem}. See {log}')
    report = decode_record((folder/'verification.json').read_text())
    setup = decode_record((folder/'setup.json').read_text())
    n = (report.get('speed_trial') or {}).get('recorded_frames')
    if n is None:
        n = (report.get('course_completion') or {}).get('recorded_frames', report.get('frames'))
    if (n != int(args[args.index('--frames')+1]) or returncode not in (None, 0, 1) or report.get('error')
            or setup['policy_parameters_sha256'] != profile_digest or setup['policy_sha256'] != policy_digest):
        raise RuntimeError(f'Incomplete or mismatched {stem}. See {folder} and {log}')
    result = dict(case=case, mode=mode, repeat=repeat, course=course, run=str(folder.relative_to(ROOT)), arguments=args)
    temporary = manifest.with_suffix('.tmp')
    temporary.write_text(json.dumps(result, indent=2)+'\n')
    temporary.replace(manifest)
    print(f'Recorded {stem} in {folder.name}', flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('output', type=Path)
    p.add_argument('--cases', nargs='+', choices=CASES, default=CASES)
    p.add_argument('--modes', nargs='+', choices=MODES, default=MODES)
    p.add_argument('--repeats', nargs='+', type=int, default=[1])
    p.add_argument('--jobs', type=int, choices=(1, 2), default=2)
    p.add_argument('--domain', type=int, default=84)
    opts = p.parse_args()
    output = opts.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    profile = output/'policy_parameters.toml'
    settings = tomllib.loads(DEFAULT_FILE.read_text())
    if settings['pan']['pursuit_preview_radius_m'] != 1. or settings['pursuit']['lookahead_m'] != 1.:
        p.error('This study requires the 1 m fixed wheel preference and independent 1 m camera setting')
    if profile.exists() and profile.read_bytes()!=DEFAULT_FILE.read_bytes():
        p.error('Existing study profile differs from the current policy. Use another output folder.')
    profile.write_bytes(DEFAULT_FILE.read_bytes())
    tasks = list(itertools.product(dict.fromkeys(opts.repeats), dict.fromkeys(opts.cases), dict.fromkeys(opts.modes)))

    def lane(index):
        for repeat, case, mode in tasks[index::opts.jobs]:
            trial(output, case, mode, repeat, opts.domain+index, profile)

    with ThreadPoolExecutor(opts.jobs) as pool:
        list(pool.map(lane, range(opts.jobs)))


if __name__ == '__main__':
    main()
