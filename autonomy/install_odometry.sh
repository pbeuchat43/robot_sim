#!/usr/bin/env bash
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
# Install only the official Python binding. Isaac Sim already supplies the
# x86 CUDA 12 libraries. Use the activation snippet only for the VO process.
set -euo pipefail
sim=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
cache="$sim/.local/odometry"
name=cuvslam-17.0.1+cu12-cp312-abi3-manylinux_2_39_x86_64.whl
sha=a02e41dae6e2b6547a0cad81ff59743e5224a8f23d0c4fd42fac095e4a37ac2b
site="$cache/site-17.0.1-cu12"
mkdir -p "$cache"
exec 9>"$cache/install.lock"
flock 9
if [[ ! -d "$site" ]]; then
    stage=$(mktemp -d "$cache/install.XXXXXXXX")
    trap 'rm -rf -- "$stage"' EXIT
    if [[ ! -f "$cache/$name" ]]; then
        wget -q --show-progress -O "$stage/$name" "https://github.com/nvidia-isaac/cuVSLAM/releases/download/v17.0.1/$name"
        printf '%s  %s\n' "$sha" "$stage/$name" | sha256sum --check
        mv "$stage/$name" "$cache/$name"
    fi
    printf '%s  %s\n' "$sha" "$cache/$name" | sha256sum --check
    unzip -q "$cache/$name" -d "$stage/site"
    mv "$stage/site" "$site"
fi
source "$sim/autonomy/odometry-env.sh"
"$sim/setup/with-detector.sh" python -c 'import cuvslam; print("NVIDIA cuVSLAM", cuvslam.get_version()[0])'
