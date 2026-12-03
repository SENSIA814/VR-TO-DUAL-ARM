#!/usr/bin/env bash
set -e
usage="启动连续示教录制.sh [--simulate]  ·  用 start 开始采样，stop 保存整段"
if [[ $# -eq 1 && ( $1 == --help || $1 == -h ) ]]; then echo "$usage"; exit 0; fi
if [[ $# -gt 1 || ( $# -eq 1 && $1 != --simulate ) ]]; then echo "$usage" >&2; exit 2; fi
project="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec bash "$project/启动机械臂重力拖动.sh" --continuous "$@"
