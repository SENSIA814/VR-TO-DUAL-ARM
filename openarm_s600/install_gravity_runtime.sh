#!/usr/bin/env bash
# Run on the S600 itself, with the ROS 2 Jazzy apt repository configured.
set -eo pipefail
source /etc/os-release
if [[ ${VERSION_CODENAME:-} != noble || $(dpkg --print-architecture) != arm64 ]]; then
  echo 'Run this installer on the Ubuntu 24.04 arm64 S600.' >&2
  exit 1
fi
sudo apt-get update
sudo apt-get install --no-install-recommends --no-remove \
  ros-jazzy-pinocchio python3-numpy iproute2
mkdir -p "$HOME/openarm_s600"
export LD_LIBRARY_PATH="/opt/ros/jazzy/lib:/opt/ros/jazzy/lib/aarch64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export PYTHONPATH="/opt/ros/jazzy/lib/python3.12/site-packages:/opt/ros/jazzy/local/lib/python3.12/dist-packages${PYTHONPATH:+:$PYTHONPATH}"
/usr/bin/python3 -c 'import pinocchio as pin; print("Pinocchio", pin.__version__)'
