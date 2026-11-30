#!/usr/bin/env bash
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
# Exercise the stationary C1 sensor and a separate Jazzy subscriber on this host.
set -euo pipefail
scans=12
if (( $# )); then
    if [[ $# != 2 || $1 != --scans || ! $2 =~ ^[1-9][0-9]*$ ]] || (( $2 < 2 )); then
        echo "Usage: lidar/run.sh [--scans N] (at least 2 revolutions)" >&2
        exit 2
    fi
    scans=$2
fi
sim=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
isaac=${ISAAC_SIM_ROOT:-"$sim/.local/isaac-sim-6.2.0"}
timeout_s=${ROBOT_SIM_TIMEOUT:-180}
[[ $timeout_s =~ ^[1-9][0-9]*$ ]] || { echo "Invalid ROBOT_SIM_TIMEOUT" >&2; exit 2; }
umask 077
mkdir -p "$sim/.local/runs"
run=$(mktemp -d "$sim/.local/runs/lidar-$(date -u +%Y%m%dT%H%M%SZ)-XXXXXXXX")
socket_dir=$(mktemp -d /tmp/c1-scan-XXXXXXXX)
socket="$socket_dir/scan.sock"
echo "Run directory: $run"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-$((100 + RANDOM % 80))}
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_LOG_DIR="$run/ros"
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS ROS_DISCOVERY_SERVER
mkdir -p "$ROS_LOG_DIR"
declare -A processes=()
result="setup failed"
finish() {
    local code=$? pid
    trap - EXIT INT TERM HUP
    for pid in "${!processes[@]}"; do kill -TERM -- "-$pid" 2>/dev/null || true; done
    if (( ${#processes[@]} )); then
        sleep .8
        for pid in "${!processes[@]}"; do
            kill -KILL -- "-$pid" 2>/dev/null || true
            wait "$pid" 2>/dev/null || true
        done
    fi
    rm -f -- "$socket"
    rmdir -- "$socket_dir"
    python3 - "$run/run.json" "$code" "$result" "$scans" "$ROS_DOMAIN_ID" <<'PY'
import json, sys
from pathlib import Path
path, code, detail, count, domain = sys.argv[1:]
Path(path).write_text(json.dumps(dict(passed=int(code)==0,detail=detail,
    requested_scans=int(count),ros_domain_id=int(domain),topic="/scan",
    publisher="publication.json",observer="verification.json"),indent=2)+"\n")
PY
    echo "$result ($run/run.json)"
    exit "$code"
}
trap finish EXIT
trap 'result="run interrupted"; exit 130' HUP INT TERM
start() {
    local name=$1
    shift
    setsid env --default-signal=INT "$@" >"$run/$name.log" 2>&1 &
    processes[$!]=$name
}
[[ -x "$isaac/python.sh" && -r "$isaac/VERSION" ]]
isaac_version=$(cat "$isaac/VERSION")
[[ $isaac_version == 6.2.0 || $isaac_version == 6.2.0[-+]* ]] || { result="Expected Isaac Sim 6.2.0, found $isaac_version"; exit 1; }
{
    date -u
    echo "$isaac_version"
    cat "$sim/deployment.commit"
    sha256sum "$sim/lidar/run.sh" "$sim/lidar/render_scan.py" "$sim/lidar/bridge.py" "$sim/lidar/verify.py" \
        "$sim/models/slash_campus.usda" "$sim/scenarios/campus_c1_survey.usda"
    "$sim/setup/verify_sources.py"
    if command -v nvidia-smi >/dev/null; then nvidia-smi -L; fi
} >"$run/setup.log" 2>&1
ros="$sim/setup/with-detector.sh"
start observer "$ros" python "$sim/lidar/verify.py" --scans "$scans" --report "$run/verification.json" --timeout "$timeout_s"
start publisher "$ros" python "$sim/lidar/bridge.py" --scans "$scans" --socket "$socket" --report "$run/publication.json" --timeout "$timeout_s"
start renderer "$isaac/python.sh" "$sim/lidar/render_scan.py" --scans "$scans" --socket "$socket" --scene-output "$run/scene.usda"
deadline=$((SECONDS + timeout_s))
while (( ${#processes[@]} )); do
    for pid in "${!processes[@]}"; do
        if ! kill -0 "$pid" 2>/dev/null; then
            name=${processes[$pid]}
            if ! wait "$pid"; then result="$name failed; see $name.log"; exit 1; fi
            unset 'processes[$pid]'
        fi
    done
    if (( SECONDS > deadline )); then result="timed out; see process logs"; exit 1; fi
    sleep .1
done
result="cross-process scan identity verification failed"
python3 - "$run" "$scans" <<'PY'
import json,sys
from pathlib import Path
run=Path(sys.argv[1])
def signatures(filename):
    report=json.loads((run/filename).read_text())
    if report.get("passed") is not True: raise ValueError(filename+" failed")
    return [(r["stamp_ns"],r["ranges_sha256"]) for r in report["scans"]]
sent,observed=signatures("publication.json"),signatures("verification.json")
if len(sent)!=int(sys.argv[2]) or sent!=observed:
    raise ValueError("received stamps/range arrays differ from bridge output")
PY
result="Verified $scans ROS C1 scans, timestamped transforms and surveyed ranges"
