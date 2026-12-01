#!/usr/bin/env bash
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
# Install only the official Python binding. Isaac Sim already supplies the
# x86 CUDA 12 libraries. Use the activation snippet only for the VO process.
set -euo pipefail
sim=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
cache="$sim/.local/odometry"
requirement=$(sed -n 's/^cuvslam @ //p' "$sim/../visual_odometry/python/requirements-desktop-cu12.txt")
url=${requirement%%#*}
sha=${requirement##*#sha256=}
[[ $url == https://github.com/nvidia-isaac/cuVSLAM/releases/download/* && $sha =~ ^[0-9a-f]{64}$ ]]
name=${url##*/}
site="$cache/site-17.0.1-cu12"
mkdir -p "$cache"
exec 9>"$cache/install.lock"
flock 9
if [[ ! -d "$site" ]]; then
    stage=$(mktemp -d "$cache/install.XXXXXXXX")
    trap 'rm -rf -- "$stage"' EXIT
    if [[ ! -f "$cache/$name" ]]; then
        wget -q --show-progress -O "$stage/$name" "$url"
        printf '%s  %s\n' "$sha" "$stage/$name" | sha256sum --check
        mv "$stage/$name" "$cache/$name"
    fi
    printf '%s  %s\n' "$sha" "$cache/$name" | sha256sum --check
    unzip -q "$cache/$name" -d "$stage/site"
    mv "$stage/site" "$site"
fi
source "$sim/autonomy/odometry-env.sh"
"$sim/setup/with-detector.sh" python -c 'import cuvslam; print("NVIDIA cuVSLAM", cuvslam.get_version()[0])'
