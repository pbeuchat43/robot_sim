#!/usr/bin/env bash
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
# Run the pinned detector against the Isaac Sim stop sign and retain the evidence.
set -euo pipefail
if (( $# )); then
    echo "Usage: [ISAAC_SIM_ROOT=/path/to/isaac] perception/run.sh" >&2
    exit 2
fi
sim=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
state="$sim/.local"
isaac="${ISAAC_SIM_ROOT:-$state/isaac-sim-6.2.0}"
engine="$state/models/coco.engine"
profile="$sim/../rgbd_object_detector/models/yolov8n-coco80.json"
deadline=${ROBOT_SIM_TIMEOUT:-600}
[[ $deadline =~ ^[1-9][0-9]{0,4}$ ]] || { echo "Invalid ROBOT_SIM_TIMEOUT in seconds" >&2; exit 2; }

umask 077
mkdir -p "$state/runs"
run=$(mktemp -d "$state/runs/$(date -u +%Y%m%dT%H%M%SZ)-XXXXXXXX")
id=${run##*/}
socket_dir=$(mktemp -d /tmp/robot-sim-XXXXXXXX)
socket="$socket_dir/rgbd.sock"
namespace="/isaac_${id//-/_}"
frames="$namespace/camera/frames"
detections="$namespace/detector/capture_detections"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-$((20 + RANDOM % 70))}
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_LOG_DIR="$run/ros"
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS ROS_DISCOVERY_SERVER
mkdir -p "$ROS_LOG_DIR"
echo "Run directory: $run"

detector= adapter= renderer=
reason="launcher interrupted or setup failed"
die() { reason="$*"; echo "$reason" >&2; exit 1; }

# Each process owns a separate session; signals target only this run's group.
stop_group() {
    local pid=$1 signal expires
    [[ -n $pid ]] || return 0
    for signal in INT TERM KILL; do
        kill -0 -- "-$pid" 2>/dev/null || break
        kill "-$signal" -- "-$pid" 2>/dev/null || true
        expires=$((SECONDS + 5))
        while kill -0 -- "-$pid" 2>/dev/null && (( SECONDS < expires )); do sleep .1; done
    done
    wait "$pid" 2>/dev/null || true
}
finish() {
    local code=$?
    trap - EXIT INT TERM HUP
    stop_group "$renderer"
    stop_group "$adapter"
    stop_group "$detector"
    rm -f -- "$socket"
    rmdir -- "$socket_dir"
    python3 - "$run/run.json" "$code" "$reason" "$ROS_DOMAIN_ID" "$namespace" <<'PY'
import json, sys
from pathlib import Path
path, code, reason, domain, namespace = sys.argv[1:]
Path(path).write_text(json.dumps(dict(passed=int(code) == 0, exit_code=int(code),
    detail=reason, ros_domain_id=domain, ros_namespace=namespace,
    adapter_report="verification.json"), indent=2) + "\n")
PY
    echo "$reason ($run/run.json)"
    exit "$code"
}
trap finish EXIT
trap 'reason="interrupted by signal"; exit 130' INT TERM HUP
[[ -x "$isaac/python.sh" ]] || die "Missing Isaac Sim python.sh at $isaac"
[[ -r "$isaac/VERSION" ]] || die "Missing Isaac Sim VERSION at $isaac"
isaac_version=$(cat "$isaac/VERSION")
[[ $isaac_version == 6.2.0 || $isaac_version == 6.2.0[-+]* ]] || die "Expected Isaac Sim 6.2.0, found $isaac_version"
[[ -r "$engine" && -r "$engine.json" && -r "$profile" ]] || die "Missing COCO engine, manifest, or detector profile"
cp -- "$engine.json" "$run/engine-manifest.json"
{
    date -u
    uname -srmo
    printf 'isaac=%s\nisaac_version=%s\nengine=%s\nprofile=%s\nsocket=%s\n' "$isaac" "$isaac_version" "$engine" "$profile" "$socket"
    printf 'ROS_DOMAIN_ID=%s\nnamespace=%s\ndiscovery=%s\n' "$ROS_DOMAIN_ID" "$namespace" "$ROS_AUTOMATIC_DISCOVERY_RANGE"
    cat "$sim/deployment.commit"
    sha256sum "$profile" "$engine" "$sim/perception/adapter.py" "$sim/perception/render_sign.py" "$sim/perception/run.sh"
    if [[ -x "$sim/setup/verify_sources.py" ]]; then "$sim/setup/verify_sources.py"; fi
    if command -v nvidia-smi >/dev/null; then nvidia-smi -L || true; fi
} >"$run/setup.log" 2>&1

ros="$sim/setup/with-detector.sh"
# GNU env resets SIGINT, which noninteractive shells may ignore in background jobs.
setsid env --default-signal=INT "$ros" ros2 run rgbd_object_detector detector_node --ros-args \
    -r "__ns:=$namespace" -r __node:=detector -r "frames:=$frames" \
    -p "engine_path:=$engine" -p "model_profile:=$profile" -p use_sim_time:=false \
    >"$run/detector.log" 2>&1 &
detector=$!
setsid env --default-signal=INT "$ros" python "$sim/perception/adapter.py" \
    --socket "$socket" --engine "$engine" --profile "$profile" --timeout "$deadline" \
    --frames-topic "$frames" --detections-topic "$detections" --report "$run/verification.json" \
    >"$run/adapter.log" 2>&1 &
adapter=$!
expires=$((SECONDS + deadline))
while [[ ! -S "$socket" ]]; do
    kill -0 "$detector" 2>/dev/null || die "Detector exited during startup; see detector.log"
    kill -0 "$adapter" 2>/dev/null || die "Adapter exited during startup; see adapter.log"
    (( SECONDS < expires )) || die "Timed out waiting for the adapter socket"
    sleep .1
done

setsid env --default-signal=INT "$isaac/python.sh" "$sim/perception/render_sign.py" --socket "$socket" \
    >"$run/renderer.log" 2>&1 &
renderer=$!
renderer_complete=false
while kill -0 "$adapter" 2>/dev/null; do
    kill -0 "$detector" 2>/dev/null || die "Detector exited before verification; see detector.log"
    if ! $renderer_complete && ! kill -0 "$renderer" 2>/dev/null; then
        wait "$renderer" || die "Renderer failed; see renderer.log"
        renderer_complete=true
        # The adapter may still be draining a final capture from DDS.
        (( SECONDS + 6 >= expires )) || expires=$((SECONDS + 6))
    fi
    (( SECONDS < expires )) || die "Timed out waiting for matched detections; see renderer.log and adapter.log"
    sleep .2
done
wait "$adapter" || die "Adapter verification failed; see adapter.log and verification.json"
python3 -c 'import json,sys; sys.exit(0 if json.load(open(sys.argv[1]))["passed"] is True else 1)' \
    "$run/verification.json" || die "Missing or unsuccessful adapter verification report"

# The adapter closed its socket after verification. Let Kit finish and check its
# actual exit status, including failures during shutdown following a positive match.
if ! $renderer_complete; then
    shutdown_deadline=$((SECONDS + 60))
    while kill -0 "$renderer" 2>/dev/null; do
        (( SECONDS < shutdown_deadline )) || die "Renderer did not shut down after verification"
        sleep .2
    done
    wait "$renderer" || die "Renderer failed after verification; see renderer.log"
fi
reason="Verified the stop sign at both optical depths and the renderer exited successfully"
