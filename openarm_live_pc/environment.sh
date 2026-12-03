#!/usr/bin/env bash
openarm_live_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
source "$openarm_live_root/install/local_setup.bash"
if [[ -n "${OPENARM_PINOCCHIO_PREFIX:-}" ]]; then
  openarm_pin_arch="$(dpkg-architecture -qDEB_HOST_MULTIARCH)"
  export CMAKE_PREFIX_PATH="$OPENARM_PINOCCHIO_PREFIX${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
  export LD_LIBRARY_PATH="$OPENARM_PINOCCHIO_PREFIX/lib:$OPENARM_PINOCCHIO_PREFIX/lib/$openarm_pin_arch${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
  export PYTHONPATH="$OPENARM_PINOCCHIO_PREFIX/lib/python3.10/site-packages:$OPENARM_PINOCCHIO_PREFIX/local/lib/python3.10/dist-packages${PYTHONPATH:+:$PYTHONPATH}"
fi
export PYTHONPATH="$(dirname "$openarm_live_root")${PYTHONPATH:+:$PYTHONPATH}"
export ROS_DOMAIN_ID="${OPENARM_MOTION_ROS_DOMAIN_ID:-193}"
export ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR="$openarm_live_root/log/ros"
mkdir -p "$ROS_LOG_DIR"
