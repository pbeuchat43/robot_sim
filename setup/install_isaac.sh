#!/usr/bin/env bash
# Install the NVIDIA standalone distribution in this checkout's ignored .local.
set -euo pipefail
base=$(cd "$(dirname "$0")/../" && pwd)/.local
archive=isaac-sim-standalone-6.2.0-linux-x86_64.zip
digest=aac4f9065f36d56f56a6523931710fad3ea9c3e5eeb067b781fa53098fcf19f2
target=$base/isaac-sim-6.2.0
mkdir -p "$base/downloads"
exec 9>"$base/install-isaac.lock"
flock 9
if [[ -x $target/isaac-sim.compatibility_check.sh && -x $target/python.sh ]]; then
    echo "Isaac Sim install already present at $target"
    exit 0
fi
if [[ -e $target ]]; then
    echo "Incomplete or unrecognized installation at $target" >&2
    exit 1
fi
cd "$base/downloads"
if ! echo "$digest  $archive" | sha256sum --check --status 2>/dev/null; then
    wget --continue --no-verbose --timeout=45 --tries=4 \
        "https://downloads.isaacsim.nvidia.com/$archive" -O "$archive"
    echo "$digest  $archive" | sha256sum --check
fi
stage=$(mktemp -d "$base/isaac-unpack.XXXXXXXX")
unzip -q "$archive" -d "$stage"
test -x "$stage/isaac-sim.compatibility_check.sh"
test -x "$stage/python.sh"
test -x "$stage/isaac-sim.sh"
mv -T "$stage" "$target"
echo "Installed Isaac Sim in $target"
