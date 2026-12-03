#!/usr/bin/env bash
openarm_motion_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$openarm_motion_root/../openarm_live_pc/environment.sh"
source "$openarm_motion_root/install/local_setup.bash"
export ROS_LOG_DIR="$openarm_motion_root/log/ros"
mkdir -p "$ROS_LOG_DIR"
