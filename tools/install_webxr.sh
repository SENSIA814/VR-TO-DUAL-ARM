#!/usr/bin/env bash
# Install the headset receiver beside this checkout using Ubuntu 22.04's ROS Python ABI.
set -eo pipefail
project="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
venv="${WEBXR_VENV:-$project/.venv-webxr}"
/usr/bin/python3 -m venv --system-site-packages "$venv"
"$venv/bin/python" -m pip install -r "$project/openarm_vr/requirements-webxr.txt"
source /opt/ros/humble/setup.bash
"$venv/bin/python" - <<'PY'
from importlib.metadata import version
from pathlib import Path
import rclpy
from sensor_msgs.msg import JointState
from teleop_xr import Teleop, THIS_DIR
assert (Path(THIS_DIR) / "dist/index.html").is_file(), "WebXR frontend missing"
print("ROS 2 / teleop-xr", version("teleop-xr"), "ready")
PY
