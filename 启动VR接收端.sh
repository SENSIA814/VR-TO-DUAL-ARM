#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
venv="${WEBXR_VENV:-$PWD/.venv-webxr}"
if [[ ! -x "$venv/bin/python" ]]; then
  echo '先在工程目录运行 bash tools/install_webxr.sh 安装 WebXR 接收端。' >&2
  exit 1
fi
source /opt/ros/humble/setup.bash
if [[ ! -f openarm_live_pc/install/local_setup.bash ]]; then
  echo '先运行 bash openarm_live_pc/build.sh 编译模型包。' >&2
  exit 1
fi
source openarm_live_pc/install/local_setup.bash
export ROS_DOMAIN_ID="${OPENARM_MOTION_ROS_DOMAIN_ID:-193}" ROS_LOCALHOST_ONLY=1
export PYTHONPATH="$PWD${PYTHONPATH:+:$PYTHONPATH}"
export ROS_LOG_DIR="$PWD/openarm_vr/log/ros"
mkdir -p "$ROS_LOG_DIR"
exec "$venv/bin/python" -m openarm_vr.receiver "$@"
