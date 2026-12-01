#!/usr/bin/env bash
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
# Build the pinned Jazzy camera/detector interfaces and C++ TensorRT node.
set -euo pipefail
sim=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
workspace=$(dirname "$sim")
state="$sim/.local/detector"
setup="$sim/setup"
downloads="$state/downloads"
mkdir -p "$downloads"
cd "$state"
exec 9>install.lock
flock 9
"$setup/verify_sources.py"

pixi_archive="$downloads/pixi.tar.gz"
pixi_hash=6d2a576bde0a7b26533a068fec0aea6e4ee21c36668efc1dc73fce90110906ae
if [[ ! -f "$pixi_archive" ]] || ! echo "$pixi_hash  $pixi_archive" | sha256sum --check --status; then
    wget -qO "$pixi_archive.part" https://github.com/prefix-dev/pixi/releases/download/v0.84.2/pixi-x86_64-unknown-linux-musl.tar.gz
    echo "$pixi_hash  $pixi_archive.part" | sha256sum --check
    mv "$pixi_archive.part" "$pixi_archive"
fi
tar -xOzf "$pixi_archive" pixi > pixi.new
chmod +x pixi.new
mv -f pixi.new pixi
export PIXI_CACHE_DIR="$state/cache" PIXI_HOME="$state/pixi-home"
cp "$setup/detector-pixi.toml" pixi.toml
cp "$setup/detector-pixi.lock" pixi.lock
./pixi install --locked
bash "$setup/detector-nvidia.sh"

deployment_commit=$(<"$sim/deployment.commit")
read -r vision_url vision_commit < <(
    git -C "$workspace/robot_deployment" show "$deployment_commit:sources.json" |
        python3 -c 'import json, sys; pin = json.load(sys.stdin)["dependencies"]["vision_msgs"]; print(pin["url"], pin["commit"])'
)
if [[ ! -d vision_msgs ]]; then
    git clone --quiet --no-checkout "$vision_url" vision_msgs
    git -C vision_msgs checkout --quiet --detach "$vision_commit"
fi
[[ $(git -C vision_msgs rev-parse HEAD) == "$vision_commit" ]] && [[ -z $(git -C vision_msgs status --porcelain) ]] || {
    echo "The local vision_msgs checkout must match pinned revision $vision_commit." >&2
    exit 1
}
export CMAKE_BUILD_PARALLEL_LEVEL=${CMAKE_BUILD_PARALLEL_LEVEL:-4}
export MAKEFLAGS=${MAKEFLAGS:--j$CMAKE_BUILD_PARALLEL_LEVEL}
./pixi run --as-is colcon --log-base log build --base-paths \
    vision_msgs/vision_msgs "$workspace/rgbd_camera/rgbd_camera_interfaces" \
    "$workspace/rgbd_object_detector/rgbd_object_detector_interfaces" "$workspace/visual_odometry/visual_odometry_interfaces" \
    --merge-install --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release

nvidia="$state/nvidia/usr"
lib="$nvidia/lib/x86_64-linux-gnu"
"$setup/with-detector.sh" colcon --log-base log build --base-paths \
    "$workspace/rgbd_object_detector/rgbd_object_detector" --merge-install --cmake-args \
    -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release \
    "-DCUDAToolkit_ROOT=$nvidia/local/cuda-13.2" \
    "-DTENSORRT_INCLUDE_DIR=$nvidia/include/x86_64-linux-gnu" \
    "-DTENSORRT_LIBRARY=$lib/libnvinfer.so.10" \
    "-DONNX_PARSER_LIBRARY=$lib/libnvonnxparser.so.10"
