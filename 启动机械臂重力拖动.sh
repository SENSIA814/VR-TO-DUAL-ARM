#!/usr/bin/env bash
set -eo pipefail
project="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$project/openarm_motion_pc/environment.sh"
exec 9>"$project/openarm_motion_pc/.motion.lock"
flock -n 9 || { echo '已有双臂控制会话，请先支撑双臂、失能并退出原会话。'; exit 1; }
exec /usr/bin/python3 -u -m openarm_motion_pc.hand_guiding "$@"
