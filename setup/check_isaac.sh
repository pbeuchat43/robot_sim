#!/usr/bin/env bash
# Run each vendor check and record its independent outcome.
set -eu
sim=$(cd "$(dirname "$0")/.." && pwd)
isaac=${ISAAC_SIM_ROOT:-"$sim/.local/isaac-sim-6.2.0"}
mkdir -p "$sim/.local/runs"
out=$(mktemp -d "$sim/.local/runs/isaac-XXXXXXXX")
echo "Isaac logs: $out"
test -x "$isaac/python.sh"
cd "$isaac"
result=0
check() {
    local name=$1 marker=$2
    shift 2
    echo "Running $name"
    if timeout --kill-after=15s 600s "$@" >"$out/$name.log" 2>&1 &&
            grep -aF -- "$marker" "$out/$name.log"; then
        echo "$name passed"
    else
        echo "$name failed: $out/$name.log" >&2
        result=1
    fi
}
check compatibility 'System checking result: PASSED' \
    ./isaac-sim.compatibility_check.sh --/app/quitAfter=100 --no-window \
    --/persistent/renderer/startupMessageDisplayed=true
# The 6.2 Test Kit button runs this mini app for 100 updates and looks for "app ready".
# Use the Isaac base app's setting for the startup dialog. Warnings are still logged.
check test-kit ' app ready' ./kit/omni.app.mini.sh --/app/quitAfter=100 --no-window \
    --/persistent/renderer/startupMessageDisplayed=true
check stock-scene 'STOCK_SCENE_OK' ./python.sh "$sim/setup/stock_scene.py"
exit "$result"
