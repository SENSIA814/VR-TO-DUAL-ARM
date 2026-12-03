#!/usr/bin/env bash
set -e
usage="启动单点示教录制.sh [--simulate]  ·  拖动后输入编号保存关键点"
if [[ $# -eq 1 && ( $1 == --help || $1 == -h ) ]]; then echo "$usage"; exit 0; fi
if [[ $# -gt 1 || ( $# -eq 1 && $1 != --simulate ) ]]; then echo "$usage" >&2; exit 2; fi
project="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec bash "$project/启动机械臂重力拖动.sh" "$@"
