#!/usr/bin/env bash
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
# Reproduce the forward replay transport comparison on an isolated workstation.
set -euo pipefail
if [[ $# != 6 || ( $5 != full && $5 != segments ) ]]; then
  echo "usage: $0 RECORDING SELECTED_PREFIX PROBE_PREFIX OUTPUT_DIR {full|segments} FIRST_ROS_DOMAIN" >&2
  exit 2
fi
recording=$(realpath "$1")
selected=$(realpath "$2")
probe=$(realpath "$3")
output=$(realpath -m "$4")
group=$5
domain=$6
sim=$(cd "$(dirname "$0")/.." && pwd)
cd "$sim"
mkdir -p "$output"
unset FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_BUILTIN_TRANSPORTS
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

replay() {
  local name=$1 active_prefix=$2
  shift 2
  export ROS_LOG_DIR="$output/$name.logs" ROS_DOMAIN_ID=$domain
  ./setup/with-detector.sh bash -c '
    source "$1/setup.bash" && shift
    export PYTHONPATH="$PWD/.local/export-tools/venv/lib/python3.12/site-packages:$PYTHONPATH"
    exec python autonomy/compare_odometry_replay.py ros "$@"
  ' bash "$selected" "$recording" "$output/$name.json" --prefix "$active_prefix" --estimator-mode vo "$@"
  domain=$((domain+1))
}
profile="$sim/../rgbd_camera/tools/fastdds_local_frames.xml"
if [[ $group == full ]]; then
  replay split-final "$probe" --delivery-trace
  export FASTRTPS_DEFAULT_PROFILES_FILE="$(realpath "$profile")"
  replay shared-final "$probe" --delivery-trace
  replay shared-uninstrumented "$selected"
else
  # Use an exact 160-capture prefix from the same forward recording. Change
  # only the publisher segment size between these two explicit SHM profiles.
  python3 - "$recording" "$profile" "$output" <<'PY'
import itertools
import json
from pathlib import Path
import shutil
import sys

source, profile, output = map(Path, sys.argv[1:])
subset = output / "first-160"
(subset / "stereo").mkdir(parents=True)
setup = json.loads((source / "setup.json").read_text())
setup["settings"]["frames"] = 160
(subset / "setup.json").write_text(json.dumps(setup) + "\n")
if (source / "policy_parameters.toml").is_file():
    shutil.copyfile(source / "policy_parameters.toml", subset / "policy_parameters.toml")
with (source / "frames.jsonl").open() as original, (subset / "frames.jsonl").open("w") as short:
    for line in itertools.islice(original, 160):
        short.write(line)
        name = f"{json.loads(line)['sequence']:06}.npy"
        (subset / "stereo" / name).symlink_to(source / "stereo" / name)
template = profile.read_text().replace("<maxMessageSize>8388608", "<maxMessageSize>65500")
for size in (524288, 134217728):
    (output / f"segment-{size}.xml").write_text(template.replace("<segment_size>134217728", f"<segment_size>{size}"))
PY
  recording="$output/first-160"
  for size in 524288 134217728; do
    export FASTRTPS_DEFAULT_PROFILES_FILE="$output/segment-$size.xml"
    replay "segment-$size" "$probe" --delivery-trace
  done
fi
