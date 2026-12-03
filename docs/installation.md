# 安装与构建

PC 负责 WebXR 接收、Pinocchio、MoveIt 和 RViz。S600 负责 USB-CAN 和本地 100 Hz 电机控制。只运行模拟时，完成 PC 部分即可。

## PC · Ubuntu 22.04 amd64

先配置 ROS 2 Humble 软件源，在 Bash 中进入仓库根目录，再安装所需包。项目使用系统 Python 3.10 与 ROS 的二进制接口。[ROS 2 Humble 安装指南](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)

```bash
sudo apt-get update
sudo apt-get install --no-remove \
  build-essential cmake qtbase5-dev python3-colcon-common-extensions \
  python3-venv python3-numpy python3-scipy python3-yaml python3-pyqt5 python3-paramiko \
  ros-humble-desktop ros-humble-moveit ros-humble-pinocchio ros-humble-xacro \
  ros-humble-control-msgs openssh-client openssl

bash openarm_motion_pc/build.sh
bash tools/install_webxr.sh
```

第一个脚本先准备 V2 模型、编译描述包和 MoveIt 配置包，再编译 Pinocchio 逆解插件、场景检查器和 RViz 夹爪面板。第二个脚本把头显接收端的 Python 依赖装入仓库的虚拟环境。

```bash
source openarm_motion_pc/environment.sh
/usr/bin/python3 -c 'import pinocchio as pin; print("Pinocchio", pin.__version__)'
ros2 pkg prefix openarm_description
ros2 pkg prefix openarm_pinocchio_ik
/usr/bin/python3 openarm_live_pc/fetch_meshes.py --check
```

### 模型资源与离线构建

双臂预设使用 22 个视觉及碰撞网格，共 21,667,957 字节。构建脚本从 Enactic 的固定提交下载文件，并逐一对照仓库内的 SHA-256 清单。URDF、夹爪配置、SRDF 和控制参数随本仓库分发。运动学与可视化共用这套模型。[网格来源与固定版本](https://github.com/enactic/openarm_description/tree/846a82d8baf64efdbb7f55c7f64b9b004939061b) · [SHA-256 清单](../openarm_live_pc/meshes.sha256) · [模型许可证](../openarm_live_pc/src/openarm_description/LICENSE.txt)

离线机器可从另一台已完成构建的 PC 复制整个 `openarm_live_pc/src/openarm_description` 目录作为缓存，然后在新仓库根目录运行以下命令。已安装的系统依赖和 WebXR 依赖需要事先准备。

```bash
OPENARM_MODEL_CACHE=/path/to/cached/openarm_description bash openarm_motion_pc/build.sh
```

## S600 · Ubuntu 24.04 arm64

真机使用 PEAK PCAN-USB Pro FD。右臂接设备通道 0，左臂接通道 1。程序按 USB 通道识别两条总线。CAN-FD 仲裁速率为 1 Mbit/s，数据速率为 5 Mbit/s。

在板上配置 ROS 2 Jazzy 软件源。将仓库中的 `openarm_s600/install_gravity_runtime.sh` 复制到板上，用运行机械臂程序的同一账号执行。脚本通过 APT 安装 ARM64 Pinocchio 和依赖，验证 Python 可以加载库，并在用户目录创建驱动锁使用的目录。[ROS 2 Jazzy 安装指南](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)

```bash
# 在 PC 上执行，替换成自己的 SSH 用户与主机
scp openarm_s600/install_gravity_runtime.sh USER@S600_HOST:~/
ssh -t USER@S600_HOST 'bash ~/install_gravity_runtime.sh'
```

S600 需要有 `peak_usb` 驱动并允许控制账号访问 SocketCAN。如果仓库的启动程序需要配置尚未启动的 CAN 接口，该账号还需具有对应 `ip link set` 命令的非交互 sudo 权限。也可由管理员事先配置两条 CAN-FD 接口。板上用下面的只读命令确认接口、速率和状态。

```bash
ip -details link show type can
```

实际执行程序由 PC 通过 SSH 部署到板端用户缓存；S600 上只运行本地执行器。首次连接时在 PC 上核对并接受板端主机密钥。具体启动步骤见[项目首页](../README.md)。
