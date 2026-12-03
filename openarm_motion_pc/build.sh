#!/usr/bin/env bash
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
bash "$root/../openarm_live_pc/build.sh"
source "$root/../openarm_live_pc/environment.sh"
cd "$root"
colcon --log-base log/build build --base-paths src --parallel-workers 1 \
  --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
