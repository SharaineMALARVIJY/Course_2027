#!/usr/bin/env bash
set -euo pipefail

repo_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
driver="$repo_dir/src/rplidar_ros"
patch="$repo_dir/docs/rplidar-c1-range-min-8cm.patch"

if [[ ! -f "$driver/src/rplidar_node.cpp" ]]; then
    printf '%s\n' 'Importer rplidar_ros avec vcs import avant d’appliquer le correctif.' >&2
    exit 1
fi

if git -C "$driver" apply --reverse --check "$patch" 2>/dev/null; then
    exit 0
fi

git -C "$driver" apply "$patch"
