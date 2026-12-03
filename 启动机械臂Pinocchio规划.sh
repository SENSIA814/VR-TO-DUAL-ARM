#!/usr/bin/env bash
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)/openarm_motion_pc"
sim=false;rviz=true;panel=true;vr=false;operator=planning
export OPENARM_GRAVITY_SCALE=0
for arg in "$@"; do
  case "$arg" in
    --simulate) sim=true;;
    --headless) rviz=false;panel=false;;
    --vr) vr=true;panel=false;;
    --continuous-playback) operator=continuous;;
    --gravity) export OPENARM_GRAVITY_SCALE=1;;
    --gravity-scale=*) export OPENARM_GRAVITY_SCALE="${arg#*=}";;
    --help|-h) echo '双臂 Pinocchio / MoveIt。--gravity 启用重力前馈，--gravity-scale=0.35 指定模型倍率（0～1）。--simulate 模拟，--headless 无窗口，--continuous-playback 打开连续示教回放。'; exit 0;;
    *) echo "未知参数: $arg" >&2; exit 2;;
  esac
done
if [[ "$vr" == true && "$operator" == continuous ]]; then
  echo 'VR 和连续示教回放需要各自独立启动。' >&2
  exit 2
fi
validator="$root/install/openarm_pinocchio_ik/lib/openarm_pinocchio_ik/openarm_state_validator"
[[ -f "$root/install/local_setup.bash" && -x "$validator" && ! "$root/src/openarm_pinocchio_ik/src/state_validator.cpp" -nt "$validator" && -f "$root/install/openarm_pinocchio_ik/lib/libgripper_panel.so" ]] || bash "$root/build.sh"
source "$root/environment.sh"
exec 9>"$root/.motion.lock"
flock -n 9 || { echo '规划会话已在运行，请使用已有窗口。'; exit 1; }
echo "OpenArm Pinocchio IK / MoveIt — simulation=$sim，重力前馈倍率 $OPENARM_GRAVITY_SCALE"
echo '初始状态 DISABLED。由操作者在面板使能并发起运动。'
exec ros2 launch "$root/motion.launch.py" simulation:="$sim" rviz:="$rviz" panel:="$panel" vr:="$vr" operator:="$operator"
