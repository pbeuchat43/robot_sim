#!/usr/bin/env bash
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
# Install a wheel for all the workstation Python runtimes used by this checkout.
set -euo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
source_path=${1:-"$root/../cone_policy"}
python=${POLICY_BUILD_PYTHON:-"$root/.local/export-tools/venv/bin/python"}
if [[ ! -x "$python" ]]; then python=python3; fi
mkdir -p "$root/.local/policy-wheels"
stage=$(mktemp -d "$root/.local/policy-build-XXXXXXXX")
trap 'rm -rf -- "$stage"' EXIT
if [[ $# -eq 0 ]]; then
    revision=$(cat "$root/cone_policy.commit")
    mkdir "$stage/source"
    git -C "$source_path" archive --format=tar "$revision" | tar -x -C "$stage/source"
    source_path="$stage/source"
fi
if [[ -d "$source_path" ]]; then
    # The workstation tools already supply setuptools. Avoid fetching packages
    # or replacing NumPy/SciPy in Isaac and the detector's ROS environment.
    SOURCE_DATE_EPOCH=315532800 "$python" -m pip wheel --disable-pip-version-check --no-cache-dir \
        --no-build-isolation --no-deps --no-index --wheel-dir "$stage" "$source_path"
    wheels=("$stage"/cone_policy-*-py3-none-any.whl)
    wheel=${wheels[0]}
else
    wheel=$source_path
fi
if [[ ! -f "$wheel" || "$(basename "$wheel")" != cone_policy-*-py3-none-any.whl ]]; then
    echo "Expected a cone_policy checkout or a built cone_policy Python wheel: $source_path" >&2
    exit 1
fi
hash=$(sha256sum "$wheel" | cut -d' ' -f1)
target="$root/.local/policy-wheels/$hash"
exec 9>"$root/.local/policy-wheels/install.lock"
flock 9
if [[ ! -d "$target" ]]; then
    "$python" -m pip install --disable-pip-version-check --no-cache-dir --no-index --no-deps --no-compile \
        --target "$stage/site" "$wheel"
    mv "$stage/site" "$target"
fi
ln -s "policy-wheels/$hash" "$stage/active"
mv -Tf "$stage/active" "$root/.local/policy"
echo "Active cone-policy wheel SHA-256: $hash"
