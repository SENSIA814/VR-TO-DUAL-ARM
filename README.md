# VR-TO-DUAL-ARM

用 PICO 4 Ultra 的两只手柄遥操 S600 上的双臂。手柄的移动与旋转控制同侧末端，食指扳机控制夹爪。可以先在 PC 的 RViz 里预览，再切换到 14 个臂关节、2 个夹爪的真机系统。

```mermaid
flowchart LR
    H[PICO 浏览器与手柄] -->|局域网 HTTPS / WebXR| P[PC · teleop-xr 接收端]
    P --> K[相对位姿 · Pinocchio IK]
    K --> R[RViz 预览]
    K --> C[MoveIt 碰撞检查]
    C -->|SSH| S[S600 · 100 Hz 本地控制]
    S -->|双通道 CAN FD| M[左右臂与夹爪]
    M -->|关节与力矩反馈| S
    S -->|SSH| R
```

## 在 PC 上启动模拟

PC 使用 Ubuntu 22.04 和 ROS 2 Humble。先克隆仓库。

```bash
git clone https://github.com/SENSIA814/VR-TO-DUAL-ARM.git
cd VR-TO-DUAL-ARM
```

按安装说明准备系统依赖后，在仓库根目录构建双臂模型和插件，再安装 WebXR 接收端。首次构建会下载并校验 22 个与实机模型匹配的网格。[安装与构建说明](docs/installation.md)

```bash
bash openarm_motion_pc/build.sh
bash tools/install_webxr.sh
```

让头显与 PC 连到同一个可互访的局域网，PC 可以通过网线接路由器。下面以 PC 的无线局域网地址 `192.168.1.160` 为例，换成你自己 PC 的地址。头显与 PC 之间无需 USB 连接。

```bash
export VR_HOST=192.168.1.160
./启动机械臂VR遥操作.sh --simulate
```

在 PICO 浏览器打开 **`https://192.168.1.160:4443`**，按提示信任这台 PC 的本地证书，进入 VR 模式。此处填写接收端 PC 的地址。先松开两侧握键，确认面板显示左右手柄，再分别验证末端移动、转动和夹爪开合。模拟模式使用本地执行器，不需要 S600。

## 真机启动

S600 使用 Ubuntu 24.04 / arm64，安装方式见[板端准备](docs/installation.md)。双臂接在同一 PEAK 双通道 CAN FD 适配器上，通道 1 对应左臂，通道 0 对应右臂。先退出模拟或其他占用机械臂的程序，再在 **PC 的项目目录**运行。现场默认 S600 为 `sunrise@192.168.1.135`。

```bash
ssh -o ControlMaster=auto -o ControlPersist=3600 -o StrictHostKeyChecking=yes \
    -S /tmp/openarm_s600_console_control -fN sunrise@192.168.1.135
export VR_HOST=192.168.1.160
./启动机械臂VR遥操作.sh --gravity
```

首次连接需先在 PC 用普通 SSH 登录并核对 S600 主机指纹。不同主机可设置 `S600_HOST`、`S600_USER`，并为该目标配置 SSH 密钥或 SSH 客户端连接复用。`--gravity` 启用 **1.0 倍模型重力前馈**，使用项目内的逐关节方向、偏置和力矩限幅。

1. 等待 PC 面板显示 S600 连接正常、16 个电机有反馈，支撑双臂并确认曲肘动作范围内没有干涉。
2. 点击 **① 使能并进入曲肘预备姿态**。确认后双臂会运动到两侧 J4 为 +90°、其余臂关节为 0° 的预备姿态。
3. 松开两侧握键和扳机，等待 `HOLD`，再点击 **② 开启 VR 跟随**。
4. 结束时点击 **暂停 VR · 保持最后目标**，支撑双臂后点击 **失能 / 释放电机**，确认反馈状态后再退出。

| 手柄操作 | 机械臂响应 |
| --- | --- |
| 按住左 / 右侧握键，移动或转动手柄 | 控制同侧末端相对握住时的位移和旋转 |
| 松开侧握键，换手势再握 | 松开时保持臂目标，再握时以当前末端和手柄姿态重新对齐 |
| 单独扣左 / 右食指扳机 | 同侧夹爪按扳机深度张开，完全松开时闭合，侧握键可以松开 |
| 已使能时按右手 A 键 | 暂停跟随并返回曲肘预备姿态，夹爪保持当前目标。到位后用面板重新开启跟随 |

## 其他入口与诊断

| 用途 | 在 PC 项目目录执行 |
| --- | --- |
| 仅启动头显接收页面 | `./启动VR接收端.sh --host "$VR_HOST"` |
| 普通双臂 MoveIt / RViz 规划 | `./启动机械臂Pinocchio规划.sh --simulate` 或真机 `./启动机械臂Pinocchio规划.sh --gravity` |
| 查看 CAN 电机反馈、手动零点标定 | `./启动机械臂上位机.sh` |
| 运行 VR 回归测试 | `source openarm_motion_pc/environment.sh` 后运行 `/usr/bin/python3 -m openarm_motion_pc.prepare`，再运行 `/usr/bin/python3 -m unittest discover -s tests -p 'test_openarm_vr*.py'` |

- **头显提示 connect error**。先用头显打开接收端终端显示的 HTTPS 地址，再检查证书、端口 4443 和 Wi-Fi 客户端隔离。页面打开后，`openarm_vr/log/receiver.json` 的帧数应随手柄输入增加。
- **有手柄数据但机械臂保持不动**。在 `openarm_vr/log/control.json` 查看当前跟随状态、手柄数据年龄与错误原因。短暂断流恢复后，先松开两侧握键和扳机，再按住一侧继续。主动点击暂停或按 A 回位后，需要在面板重新开启跟随。
- **核对实际运动与重力前馈**。`openarm_vr/log/targets.jsonl` 记录目标，`openarm_motion_pc/log/motion_status.json` 记录电机状态。使用 `--gravity` 时，`openarm_motion_pc/log/experiments/gravity_*.jsonl` 记录模型重力矩、下发前馈和实测力矩。现场可结合这些日志检查实际跟随效果。

## 发布验证

在独立的 Humble 环境从源码编译后，用本机 HTTPS / WSS 验证了接收页面、模型资源及双手柄输入。随后以模拟 S600 和 `--gravity` 运行控制链。左右手柄各移动 2 cm，两臂均产生关节运动；松握和重新握住时，模拟关节目标的跳变量为 0。右 A 长按只触发一次回位，两侧 J4 回到 90°，夹爪保持原开度。此次验收使用模拟输入和执行器，真机跟踪误差与负载力矩需要在现场测量。

本机的 MoveIt 2.5.10 在模拟电机已失能、按 Ctrl+C 关闭后，曾在 `move_group` 析构时报告退出码 `-11`。排查时请区分退出日志与运行中的动作结果，退出前先在面板确认电机状态。

## 源码导航

| 目录 | 内容 |
| --- | --- |
| [openarm_vr](openarm_vr/) | WebXR 接收、手柄映射、离合恢复、预备姿态和操作面板 |
| [openarm_live_pc](openarm_live_pc/) | 双臂模型、关节反馈映射、Pinocchio 正运动学与 RViz 配置 |
| [openarm_motion_pc](openarm_motion_pc/) | MoveIt 启动、IK 插件、独立碰撞检查和重力参数 |
| [openarm_motion](openarm_motion/) | PC–S600 通信、板端执行、重力前馈、CAN 编码及模拟器 |
| [openarm_console](openarm_console/) · [openarm_s600](openarm_s600/) | 电机监测与置零、CAN 接口识别和板端安装 |

WebXR 接收端依赖 teleop-xr。机械臂描述和 CAN 协议适配保留了上游的许可与署名，见模型目录中的许可证和 [CAN 实现说明](openarm_motion/NOTICE)。
