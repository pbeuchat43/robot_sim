#!/usr/bin/env bash
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
# Extract the desktop libraries into a user-owned prefix. No packages or drivers
# are registered with the system package manager.
set -euo pipefail
setup_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
state="$setup_dir/../.local/detector"
downloads="$state/downloads"
prefix="$state/nvidia"
mkdir -p "$downloads" "$prefix"
base_url=https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2404/x86_64
while read -r expected package; do
    archive="$downloads/$package"
    if ! [[ -f "$archive" ]] || ! echo "$expected  $archive" | sha256sum --check --status; then
        wget --continue --no-verbose --output-document="$archive.part" "$base_url/$package"
        echo "$expected  $archive.part" | sha256sum --check
        mv "$archive.part" "$archive"
    fi
    if [[ ! -f "$prefix/.$expected" ]]; then
        dpkg-deb --extract "$archive" "$prefix"
        touch "$prefix/.$expected"
    fi
done < "$setup_dir/detector-nvidia.sha256"
