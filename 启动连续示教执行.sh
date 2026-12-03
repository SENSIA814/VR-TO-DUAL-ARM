#!/usr/bin/env bash
set -e
usage="启动连续示教执行.sh [--simulate]  ·  选择一段录制，前往起点并回放"
if [[ $# -eq 1 && ( $1 == --help || $1 == -h ) ]]; then echo "$usage"; exit 0; fi
if [[ $# -gt 1 || ( $# -eq 1 && $1 != --simulate ) ]]; then echo "$usage" >&2; exit 2; fi
project="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec bash "$project/启动机械臂Pinocchio规划.sh" --gravity --continuous-playback "$@"
