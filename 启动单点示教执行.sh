#!/usr/bin/env bash
set -e
usage="启动单点示教执行.sh [--simulate]  ·  操作面板每点一次执行一个目标"
if [[ $# -eq 1 && ( $1 == --help || $1 == -h ) ]]; then echo "$usage"; exit 0; fi
if [[ $# -gt 1 || ( $# -eq 1 && $1 != --simulate ) ]]; then echo "$usage" >&2; exit 2; fi
project="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec bash "$project/启动机械臂Pinocchio规划.sh" --gravity "$@"
