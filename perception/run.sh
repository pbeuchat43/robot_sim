#!/usr/bin/env bash
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
# Run the pinned detector against the selected Isaac Sim scenario and retain the evidence.
set -euo pipefail
scenario=${1:-static}
if (( $# )); then shift; fi
camera_model=generic
fps=4
rt_subframes=4
if [[ $scenario == campus || $scenario == cones ]]; then
    fps=30
    rt_subframes=1
fi
usage() {
    echo "Usage: perception/run.sh [static | {route|campus|cones} [--fps HZ] [--rt-subframes COUNT]]" >&2
    echo "For campus and cones, add --camera-model {generic|d455|oak-d-pro-ff|oak-d-pro-ff-97|zed-2i}." >&2
    exit 2
}
[[ $scenario == static || $scenario == route || $scenario == campus || $scenario == cones ]] || usage
while (( $# )); do
    [[ $scenario != static && $# -ge 2 ]] || usage
    case "$1" in
        --camera-model)
            [[ $scenario == campus || $scenario == cones ]] || usage
            case "$2" in generic|d455|oak-d-pro-ff|oak-d-pro-ff-97|zed-2i) camera_model=$2 ;; *) usage ;; esac ;;
        --fps) [[ $2 =~ ^[1-9][0-9]*$ ]] || usage; fps=$2 ;;
        --rt-subframes) [[ $2 =~ ^[1-9][0-9]*$ ]] || usage; rt_subframes=$2 ;;
        *) usage ;;
    esac
    shift 2
done
if [[ $scenario == cones ]] && (( fps > 120 )); then usage; fi
sim=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
state="$sim/.local"
isaac="${ISAAC_SIM_ROOT:-$state/isaac-sim-6.2.0}"
engine="$state/models/coco.engine"
profile="$sim/../rgbd_object_detector/models/yolov8n-coco80.json"
if [[ $scenario == cones ]]; then
    engine="$state/models/cones.engine"
    profile="$sim/../rgbd_object_detector/models/cones.json"
fi
deadline=${ROBOT_SIM_TIMEOUT:-600}
[[ $deadline =~ ^[1-9][0-9]{0,4}$ ]] || { echo "Invalid ROBOT_SIM_TIMEOUT in seconds" >&2; exit 2; }

umask 077
mkdir -p "$state/runs"
run=$(mktemp -d "$state/runs/$(date -u +%Y%m%dT%H%M%SZ)-XXXXXXXX")
renderer_script="$sim/perception/render_sign.py"
renderer_args=()
adapter_args=()
source_files=("$sim/perception/adapter.py" "$renderer_script" "$sim/perception/run.sh")
ros=("$sim/setup/with-detector.sh")
if [[ $scenario != static ]]; then
    renderer_args=(--scene-output "$run/route.usda" --fps "$fps" --rt-subframes "$rt_subframes")
    adapter_args=(--fps "$fps")
    source_files+=("$sim/perception/route_tf.py" "$sim/perception/render_route.py"
                   "$sim/perception/route_fixture.py" "$sim/perception/route_verifier.py")
    if [[ $scenario == cones ]]; then
        renderer_script="$sim/perception/render_cones.py"
        source_files+=("$renderer_script" "$sim/perception/cone_track.py" "$sim/perception/cone_verifier.py"
                       "$sim/models/blue_cone.usda")
    else
        renderer_script="$sim/perception/render_route.py"
        renderer_args+=(--scenario "$scenario")
    fi
    if [[ $scenario == campus || $scenario == cones ]]; then
        renderer_args+=(--camera-model "$camera_model")
        adapter_args+=(--camera-model "$camera_model")
        ros=("$sim/../rgbd_camera/tools/with_local_frames.sh" "${ros[@]}")
        source_files+=("$sim/models/slash_campus.usda" "$sim/../rgbd_camera/tools/fastdds_local_frames.xml")
        source_files+=("$sim/models/camera_profiles.py" "$sim/models/camera_rig.py" "$sim/models/cameras/rigs.json")
        if [[ $camera_model != generic ]]; then
            housing=$(PYTHONPATH="$sim/models" python3 -c 'from camera_profiles import load_profile; import sys; print(load_profile(sys.argv[1]).metadata["housing"])' "$camera_model")
            source_files+=("$sim/models/cameras/$camera_model/sensor.usda" "$sim/models/cameras/housings/$housing.usdc")
        fi
        if [[ $scenario == campus ]]; then source_files+=("$sim/perception/verify_live_tf.py"); fi
    else
        source_files+=("$sim/models/slash.usda" "$sim/../robot_deployment/robot_models/example-car.yaml")
    fi
fi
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

detector= adapter= renderer= probe=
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
    stop_group "$probe"
    stop_group "$adapter"
    stop_group "$detector"
    rm -f -- "$socket"
    rmdir -- "$socket_dir"
    python3 - "$run/run.json" "$code" "$reason" "$ROS_DOMAIN_ID" "$namespace" "$scenario" <<'PY'
import json, sys
from pathlib import Path
path, code, reason, domain, namespace, scenario = sys.argv[1:]
Path(path).write_text(json.dumps(dict(passed=int(code) == 0, exit_code=int(code),
    detail=reason, ros_domain_id=domain, ros_namespace=namespace, scenario=scenario,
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
[[ -r "$engine" && -r "$engine.json" && -r "$profile" ]] || die "Missing $engine, its manifest, or $profile"
cp -- "$engine.json" "$run/engine-manifest.json"
{
    date -u
    uname -srmo
    printf 'isaac=%s\nisaac_version=%s\nengine=%s\nprofile=%s\nsocket=%s\n' "$isaac" "$isaac_version" "$engine" "$profile" "$socket"
    printf 'ROS_DOMAIN_ID=%s\nnamespace=%s\ndiscovery=%s\n' "$ROS_DOMAIN_ID" "$namespace" "$ROS_AUTOMATIC_DISCOVERY_RANGE"
    if [[ $scenario != static ]]; then printf 'route_target_hz=%s\nrt_subframes=%s\n' "$fps" "$rt_subframes"; fi
    if [[ $scenario == campus || $scenario == cones ]]; then
        printf 'camera_model=%s\n' "$camera_model"
        printf 'transport=rgbd_camera/tools/with_local_frames.sh\n'
    else
        printf 'FASTRTPS_DEFAULT_PROFILES_FILE=%s\n' "${FASTRTPS_DEFAULT_PROFILES_FILE:-}"
    fi
    cat "$sim/deployment.commit"
    sha256sum "$profile" "$engine" "${source_files[@]}"
    if [[ -x "$sim/setup/verify_sources.py" ]]; then "$sim/setup/verify_sources.py"; fi
    if command -v nvidia-smi >/dev/null; then nvidia-smi -L || true; fi
} >"$run/setup.log" 2>&1

# GNU env resets SIGINT, which noninteractive shells may ignore in background jobs.
setsid env --default-signal=INT "${ros[@]}" ros2 run rgbd_object_detector detector_node --ros-args \
    -r "__ns:=$namespace" -r __node:=detector -r "frames:=$frames" \
    -p "engine_path:=$engine" -p "model_profile:=$profile" -p use_sim_time:=false \
    >"$run/detector.log" 2>&1 &
detector=$!
if [[ $scenario == campus ]]; then
    setsid env --default-signal=INT "${ros[@]}" python "$sim/perception/verify_live_tf.py" \
        --namespace "$namespace" --report-dir "$run" --timeout "$deadline" >"$run/live-tf.log" 2>&1 &
    probe=$!
fi
setsid env --default-signal=INT "${ros[@]}" python "$sim/perception/adapter.py" \
    --scenario "$scenario" "${adapter_args[@]}" --socket "$socket" --engine "$engine" --profile "$profile" --timeout "$deadline" \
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

setsid env --default-signal=INT "$isaac/python.sh" "$renderer_script" --socket "$socket" "${renderer_args[@]}" \
    >"$run/renderer.log" 2>&1 &
renderer=$!
renderer_complete=false
while kill -0 "$adapter" 2>/dev/null; do
    kill -0 "$detector" 2>/dev/null || die "Detector exited before verification; see detector.log"
    if ! $renderer_complete && ! kill -0 "$renderer" 2>/dev/null; then
        wait "$renderer" || die "Renderer failed; see renderer.log"
        renderer_complete=true
        # Cone scoring projects the survey into each saved depth frame after
        # capture. The sign scenarios only need to drain their last DDS results.
        if [[ $scenario != cones ]] && (( SECONDS + 6 < expires )); then expires=$((SECONDS + 6)); fi
    fi
    (( SECONDS < expires )) || die "Timed out waiting for matched detections; see renderer.log and adapter.log"
    sleep .2
done
wait "$adapter" || die "Adapter verification failed; see adapter.log and verification.json"
python3 -c 'import json,sys; sys.exit(0 if json.load(open(sys.argv[1]))["passed"] is True else 1)' \
    "$run/verification.json" || die "Missing or unsuccessful adapter verification report"
if [[ -n $probe ]]; then
    wait "$probe" || die "External capture-time TF verification failed; see live-tf.json"
    probe=
fi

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
if [[ $scenario == cones ]]; then
    reason="Completed the measured-car blue cone track and verified cone detections against the source frames"
elif [[ $scenario != static ]]; then
    reason="Completed the robot route and verified capture-time stop-sign positions in world coordinates"
else
    reason="Verified the stop sign at both optical depths and the renderer exited successfully"
fi
