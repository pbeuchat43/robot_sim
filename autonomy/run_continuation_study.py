#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Run paired camera/detector/VIO drives for the optional supported-path continuation."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
import itertools
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import tomllib

from recorded_schema import decode_record

from _installed_policy import policy_source
from policy_parameters import DEFAULT_FILE, PROFILE_ENV
from run_preferred_lookahead import arguments
from variable_s import ROOT


CASES = ("round-trip", "regular", "seeded", "fork-gap3-approach", "fork", "single-row-left", "single-row-right", "single-row-irregular")
DEFAULT_OUTPUT = ROOT / ".local/continuation-study"
PREVIOUS = ROOT / ".local/preferred-lookahead"


def trial_arguments(case, mode):
    args = arguments("round-trip" if case in ("regular", "seeded") else case, mode)
    if case in ("regular", "seeded"):
        args[args.index("--course")+1] = "double-turnaround-regular"
        args[args.index("--timeout")+1] = "800"
    if case == "seeded":
        args[args.index("--cone-layout")+1] = "seeded-regular"
    return args


def check_settings(cfg, args):
    """Fail if the actual drive differs on any setting specified for the comparison."""
    for i, arg in enumerate(args):
        if arg in ("--no-adaptive", "--adaptive", "--mirror-course"):
            if cfg[arg.removeprefix("--").removeprefix("no-").replace("-", "_")] is not (arg != "--no-adaptive"):
                raise ValueError(f"Archive differs on {arg}")
        elif arg.startswith("--"):
            value = cfg[arg[2:].replace("-", "_")]
            if value is None or value != type(value)(args[i+1]):
                raise ValueError(f"Archive differs on {arg}")


def profile_for(output, arm):
    text = DEFAULT_FILE.read_text()
    expected = tomllib.loads(text)
    expected["continuation"]["enabled"] = arm == "enabled"
    if arm == "enabled":
        text, changes = re.subn(r"(?ms)(^\[continuation\]\s*\n(?:#[^\n]*\n)*)enabled = false\b", r"\1enabled = true", text)
        if changes != 1:
            raise ValueError("Expected one default-off continuation section")
    if tomllib.loads(text) != expected:
        raise ValueError("Other policy parameters changed")
    path = output / f"profile-{arm}.toml"
    if path.exists() and path.read_text() != text:
        raise ValueError(f"Existing {path} differs, select a fresh output directory")
    path.write_text(text)
    return path


def checked_run(folder, args, arm):
    setup = decode_record((folder / "setup.json").read_text())
    check_settings(setup["settings"], args)
    profile = folder / "policy_parameters.toml"
    digest = hashlib.sha256(profile.read_bytes()).hexdigest()
    if digest != setup["policy_parameters_sha256"]:
        raise ValueError(f"{folder}: profile hash changed")
    enabled = tomllib.loads(profile.read_text()).get("continuation", {}).get("enabled", False)
    if enabled != (arm == "enabled"):
        raise ValueError(f"{folder}: wrong experimental arm")
    v = decode_record((folder / "verification.json").read_text())
    count = (v.get("course_completion") or {}).get("recorded_frames", v.get("frames"))
    if v.get("error") or not v["checks"]["complete"] or count != int(args[args.index("--frames")+1]):
        raise RuntimeError(f"Incomplete native trial in {folder}")
    return setup


def log_run(log):
    if log.exists():
        with log.open() as stream:
            for line in stream:
                if line.startswith("Run directory: "):
                    return Path(line.strip().removeprefix("Run directory: "))
    return None


def trial(output, case, mode, arm, domain, profile, archive):
    args = trial_arguments(case, mode)
    stem = f"{case}-{mode}-{arm}"
    log = output / (stem + ".log")
    manifest = output / (stem + ".json")
    previous_manifest = PREVIOUS / f"{case}-{mode}-1.json"
    saved = None
    if manifest.exists():
        saved = decode_record(manifest.read_text())
        folder = ROOT / saved["run"]
    elif archive and arm == "baseline" and previous_manifest.is_file() and case not in ("regular", "seeded"):
        old = decode_record(previous_manifest.read_text())
        if old["arguments"] != args:
            raise ValueError("Archived trial differs on launch arguments")
        folder = ROOT / old["run"]
    else:
        folder = log_run(log)
        if folder and not (folder / "verification.json").exists():
            raise RuntimeError(f"Unfinished drive for {stem}, see {log}")
        if folder and decode_record((folder/"verification.json").read_text()).get("error"):
            # Preserve the launch log and the complete failed run directory for diagnosis.
            failed = output / f"{stem}-{folder.name}-failed.log"
            if failed.exists():
                raise ValueError(f"Already retained failure log {failed}")
            log.rename(failed)
            folder = None
        if folder is None:
            print(f"Starting {stem} on ROS domain {domain}", flush=True)
            env = {**os.environ, "ROS_DOMAIN_ID": str(domain), PROFILE_ENV: str(profile)}
            with log.open("w") as stream:
                code = subprocess.run([sys.executable, *args], cwd=ROOT, env=env, stdout=stream, stderr=subprocess.STDOUT).returncode
            folder = log_run(log)
            if code not in (0, 1) or folder is None:
                raise RuntimeError(f"Isaac drive failed. See {log}")
    setup = checked_run(folder, args, arm)
    if arm == "enabled" and (setup["policy_sha256"] != hashlib.sha256(policy_source().read_bytes()).hexdigest()
                             or setup["policy_parameters_sha256"] != hashlib.sha256(profile.read_bytes()).hexdigest()):
        raise ValueError(f"{folder}: existing candidate differs from current source or profile")
    entry = dict(case=case, mode=mode, arm=arm, run=str(folder.relative_to(ROOT)), arguments=args,
                 policy_sha256=setup["policy_sha256"], policy_parameters_sha256=setup["policy_parameters_sha256"])
    if saved and entry != saved:
        raise ValueError(f"{manifest}: existing trial changed")
    temporary = manifest.with_suffix(".tmp")
    temporary.write_text(json.dumps(entry, indent=2) + "\n")
    temporary.replace(manifest)
    print(f"Verified recording for {stem} in {folder.name}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument("--cases", nargs="+", choices=CASES, default=CASES)
    parser.add_argument("--modes", nargs="+", choices=("fixed", "adaptive"), default=("fixed", "adaptive"))
    parser.add_argument("--arms", nargs="+", choices=("baseline", "enabled"), default=("baseline", "enabled"))
    parser.add_argument("--jobs", type=int, choices=(1, 2), default=2)
    parser.add_argument("--domain", type=int, default=88)
    parser.add_argument("--reuse-archived-baselines", action=argparse.BooleanOptionalAction, default=True)
    opts = parser.parse_args()
    output = opts.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    profiles = {arm: profile_for(output, arm) for arm in opts.arms}
    tasks = list(itertools.product(dict.fromkeys(opts.cases), dict.fromkeys(opts.modes), dict.fromkeys(opts.arms)))

    def lane(index):
        for case, mode, arm in tasks[index::opts.jobs]:
            trial(output, case, mode, arm, opts.domain + index, profiles[arm], opts.reuse_archived_baselines)

    with ThreadPoolExecutor(opts.jobs) as pool:
        list(pool.map(lane, range(opts.jobs)))


if __name__ == "__main__":
    main()
