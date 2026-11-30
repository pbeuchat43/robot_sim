#!/usr/bin/env bash
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
# Build and verify a target-specific TensorRT engine. For an offline cone build,
# set CONE_ONNX to an existing copy of the deployment-pinned model.
set -euo pipefail
sim=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
models="$sim/.local/models"
model=${1:-coco}
usage() { echo "Usage: setup/build_engine.sh [coco|cones]" >&2; exit 2; }
(( $# <= 1 )) || usage
case "$model" in
    coco) descriptor=yolov8n-coco80.json ;;
    cones) descriptor=cones.json ;;
    *) usage ;;
esac
profile="$sim/../rgbd_object_detector/models/$descriptor"
run="$sim/setup/with-detector.sh"
engine="$models/$model.engine"
onnx="$models/$model.onnx"
test_engine="$sim/.local/detector/build/rgbd_object_detector/test_engine"
mkdir -p "$models"
exec 9>"$models/build-engine.lock"
flock 9
if [[ -e "$engine" || -e "$engine.json" ]]; then
    "$run" "$test_engine" "$engine" "$profile"
    exit
fi
stage=$(mktemp -d "$models/engine-build.XXXXXXXX")
trap 'rm -rf -- "$stage"' EXIT
if [[ "$model" == cones ]]; then
    # Read the acquisition instructions from the exact deployment revision.
    git -C "$sim/../robot_deployment" show "$(cat "$sim/deployment.commit")":sources.json > "$stage/sources.json"
    python3 - "$stage/sources.json" "$profile" > "$stage/pin" <<'PY'
import json
import sys
from pathlib import Path

manifest, profile = (json.loads(Path(path).read_text()) for path in sys.argv[1:])
cone = manifest["models"]["cones"]
if cone["onnx_sha256"] != profile["onnx_sha256"]:
    sys.exit("Cone descriptor SHA-256 differs from the deployment pin")
print(cone["source"]["url"], cone["source"]["commit"], cone["path"], cone["onnx_sha256"], sep="\n")
PY
    mapfile -t pin < "$stage/pin"
    check_cone() { printf '%s  %s\n' "${pin[3]}" "$1" | sha256sum --check; }
    if [[ -f "$onnx" ]]; then
        check_cone "$onnx"
    else
        if [[ -n ${CONE_ONNX:-} ]]; then
            cp -- "$CONE_ONNX" "$stage/cones.onnx"
        else
            git init -q --bare "$stage/upstream.git"
            git -C "$stage/upstream.git" remote add origin "${pin[0]}"
            git -C "$stage/upstream.git" fetch --no-tags --depth=1 --filter=blob:none origin "${pin[1]}"
            git -C "$stage/upstream.git" show "${pin[1]}:${pin[2]}" > "$stage/cones.onnx"
        fi
        check_cone "$stage/cones.onnx"
        mv "$stage/cones.onnx" "$onnx"
    fi
fi
"$run" ros2 run rgbd_object_detector build_engine "$onnx" "$stage/$model.engine" "$profile"
"$run" "$test_engine" "$stage/$model.engine" "$profile"
mv "$stage/$model.engine.json" "$engine.json"
mv "$stage/$model.engine" "$engine"
