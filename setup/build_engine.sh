#!/usr/bin/env bash
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
# Materialize and smoke-test a GPU-specific TensorRT engine after COCO export.
set -euo pipefail
sim=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
models="$sim/.local/models"
profile="$sim/../rgbd_object_detector/models/yolov8n-coco80.json"
run="$sim/setup/with-detector.sh"
engine="$models/coco.engine"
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
"$run" ros2 run rgbd_object_detector build_engine "$models/coco.onnx" "$stage/coco.engine" "$profile"
"$run" "$test_engine" "$stage/coco.engine" "$profile"
mv "$stage/coco.engine.json" "$engine.json"
mv "$stage/coco.engine" "$engine"
