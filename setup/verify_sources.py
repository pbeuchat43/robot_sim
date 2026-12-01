#!/usr/bin/env python3
"""Check the live sibling sources against the manifest in the selected Git object."""
import argparse
import hashlib
import json
from pathlib import Path
import re
import subprocess
import sys

SIM = Path(__file__).resolve().parents[1]
DEPLOYMENT = SIM.parent / "robot_deployment"


def git(repo, *args):
    return subprocess.check_output(["git", "-C", repo, *args], text=True).rstrip("\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--candidate-odometry-report", type=Path,
                        help="admit and fingerprint only an experimental visual_odometry checkout")
    args = parser.parse_args()
    revision = (SIM / "deployment.commit").read_text().strip()
    if not re.fullmatch(r"[0-9a-f]{40}", revision):
        raise ValueError("deployment.commit must contain a full Git commit ID")
    manifest = json.loads(git(DEPLOYMENT, "show", f"{revision}:sources.json"))
    pins = {"robot_deployment": revision}
    pins.update({name: item["commit"] for name, item in manifest["components"].items()})
    ok = True
    for name, expected in pins.items():
        repo = SIM.parent / name
        actual = git(repo, "rev-parse", "HEAD")
        changed = git(repo, "status", "--porcelain", "--untracked-files=all")
        print(f"{name:<22} {actual}  {'dirty' if changed else 'clean'}")
        if actual != expected:
            print(f"  expected {expected}", file=sys.stderr)
        if name == "visual_odometry" and args.candidate_odometry_report:
            diff = subprocess.check_output(["git","-C",repo,"diff","--binary","HEAD"])
            paths = subprocess.check_output(["git","-C",repo,"ls-files","--others","--exclude-standard","-z"])
            untracked = {}
            for raw_path in paths.split(b"\0"):
                if raw_path:
                    path = Path(raw_path.decode())
                    untracked[str(path)] = hashlib.sha256((repo/path).read_bytes()).hexdigest()
            report = dict(component=name, pinned_revision=expected, candidate_revision=actual,
                          working_tree=changed.splitlines(), tracked_diff_sha256=hashlib.sha256(diff).hexdigest(),
                          untracked_sha256=untracked)
            args.candidate_odometry_report.write_text(json.dumps(report,indent=2)+"\n")
        else:
            ok &= actual == expected and not changed
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
