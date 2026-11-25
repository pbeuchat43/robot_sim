#!/usr/bin/env bash
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
# Execute a ROS command with the workstation underlay and local message types.
set -euo pipefail
sim=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
state="$sim/.local/detector"
if (( $# == 0 )); then
    echo "Usage: setup/with-detector.sh COMMAND [ARG ...]" >&2
    exit 2
fi
export PIXI_CACHE_DIR="$state/cache" PIXI_HOME="$state/pixi-home"
export ROBOT_SIM_DETECTOR_PREFIX="$state"
export ROBOT_SIM_DISCOVERY="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"
exec "$state/pixi" run --as-is --manifest-path "$state/pixi.toml" -- bash -c '
    set -e
    state="$ROBOT_SIM_DETECTOR_PREFIX"
    if [[ -f "$state/install/local_setup.bash" ]]; then
        source "$state/install/local_setup.bash"
    fi
    export ROS_AUTOMATIC_DISCOVERY_RANGE="$ROBOT_SIM_DISCOVERY"
    export LD_LIBRARY_PATH="$state/nvidia/usr/lib/x86_64-linux-gnu:$state/nvidia/usr/local/cuda-13.2/lib64:$CONDA_PREFIX/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
    exec "$@"
' bash "$@"
