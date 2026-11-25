#!/usr/bin/env python3
"""Check the live sibling sources against the manifest in the selected Git object."""
import json
from pathlib import Path
import re
import subprocess
import sys

SIM = Path(__file__).resolve().parents[1]
DEPLOYMENT = SIM.parent / "robot_deployment"


def git(repo, *args):
    return subprocess.check_output(["git", "-C", repo, *args], text=True).strip()


def main():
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
        ok &= actual == expected and not changed
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
