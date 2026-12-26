# LinkerBot Arm Python SDK

[English](https://github.com/linker-bot/linkerbot-arm-python-sdk/blob/main/README.md) | 简体中文

用于 **A7、A7lite、P7、H75** 机械臂的 Python SDK，支持关节控制、状态读取和正逆运动学。
A7lite 支持 MIT/CSP、逐关节模式与混合控制，见 [控制模式](https://github.com/linker-bot/linkerbot-arm-python-sdk/blob/main/docs/zh/src/reference/a7lite/README.md#控制模式)。
Python 3.10+；发行包名为 `linkerbot-arm`，导入名为 `linkerbot_arm`。
四款机械臂的内置 CAN 通道统一使用 C++ Transport，Python 构造、控制和轮询调用不变。
无需设置后端环境变量。

请先完成探测，再打开臂和手。同一进程内通道配置一致时共用一个句柄、读线程和写线程。
关闭一个设备不会断开另一个。C++ 负责反馈轮询、P7 腕部心跳保持和预装的 SDK 位置轨迹调度。
联合反馈达到 100 Hz 时，A7、A7lite 和 P7 的每轴时隙用于发位置帧或补读，H75 读写时隙独立。
配套 Transport 安装包内的 C++ `ArmDevice` 统一管理型号布局、路由、驱动协议、启动检查、反馈缓存和轮询，
包括 A7lite 的 MIT/PP/CSP 混合目标、P7 腕部增益和 H75 逐轴换算。
Python 发布接口对象并接收应用输入。独立电机接口继续支持自定义 dispatcher。
实际观测间隔仍受 Python 调度、总线负载和驱动延迟影响。
若臂手的标准帧发送 ID 冲突，原生后端会拒绝打开后接入的设备。
A7、H75 和 P7 的右臂使用 51–57，左臂使用 61–67。P7 的 J6、J7 还会使用
`0x600 + 电机 ID`。A7lite 仅使用扩展帧。

## 安装

在 Python 3.10+ 虚拟环境中安装：

```bash
python -m pip install "linkerbot-arm[kinetix]"
```

pip 会同时安装 Transport。有匹配平台的 Transport wheel 时，无需本地编译或准备 C++ 源码。
从本地文件安装 2.0.0 时，将配套的 Arm 和 Transport wheel 放在 `./wheels`，执行：

```bash
python -m pip install --find-links ./wheels "linkerbot-arm[kinetix]==2.0.0" "linkerbot-transport==2.0.0"
python -m pip check
```

详细环境配置见[安装指南](https://github.com/linker-bot/linkerbot-arm-python-sdk/blob/main/docs/INSTALLATION.md)。

四款型号构造时均需要 Pinocchio。当前验证基线为 Pinocchio 4.1.0。
`kinetix` extra 声明 `pin>=4.1.0`，只负责 pip 安装依赖，不开关 SDK 的运动学功能。
已有兼容 Pinocchio 时可安装基础包 `python -m pip install linkerbot-arm`。
ROS2 Jazzy 的已验证组合和独立部署锁见 [ROS2 接入](https://github.com/linker-bot/linkerbot-arm-python-sdk/blob/main/docs/ROS2.md)；
ROS2 环境使用基础包及兼容的系统 Pinocchio。

## 快速开始

先完成 [CAN 配置](https://github.com/linker-bot/linkerbot-arm-python-sdk/blob/main/docs/zh/src/reference/can.md)，连接并上电机械臂：

```python
from linkerbot_arm import A7

with A7(side="left", interface_name="can0") as arm:
    print(arm.get_angles())  # 七个关节角，单位 rad
    print(arm.get_pose())  # TCP 位姿
```

使用 A7lite、P7 或 H75 时，将 `A7` 换成对应类；右臂使用 `side="right"`。
构造时会打开 CAN、检查电机并读取初始状态，`with` 退出时关闭连接。

P7 提供七轴关节位置控制。J1–J5 使用 PP，J6–J7 在驱动器内部使用 P-T-M 跟踪位置，力矩前馈默认是 0 N·m。
`get_torques()` 返回驱动器回报的关节力矩（N·m）。SDK 不提供整臂关节力矩控制或末端力控接口。

构造 P7 时会检查 J6–J7 的 P-T-M 模式，必要时进入 Rest 并写入、保存 Flash；模式已正确时跳过写入。
运动前须显式设置速度和加速度，详见 [P7 API](https://github.com/linker-bot/linkerbot-arm-python-sdk/blob/main/docs/zh/src/reference/p7/README.md)。

P7 的 `move_j()` / `move_p()` 使用主机关节加减速轨迹；外部 `_set_angles()` 自动限速、限加速度，
首次调用保持反馈位置，需要持续周期输入才能趋向目标。`blocking=False` 仍同步发送整段轨迹。
A7lite 软件停止持续锁存，显式 `enable()` 或成功完成 PP `home()` 后才恢复。
`close()` 等待运动参数恢复后关闭 CAN，不自动失能。具体兼容变化见[迁移说明](https://github.com/linker-bot/linkerbot-arm-python-sdk/blob/main/docs/MIGRATION.md#运动与停止行为)。

H75 支持 PP/CSP 与前两关节抱闸，电流通过 `get_currents()` 返回，扭矩暂不可用。
默认缩放参数沿用上游已测试分支，使用前应核对型号与固件。

常用导入：

```python
from linkerbot_arm import A7, A7lite, P7, H75, ControlMode, Pose
from linkerbot_arm.arm import State, WayPoint
```

## 文档

- [安装与环境配置](https://github.com/linker-bot/linkerbot-arm-python-sdk/blob/main/docs/INSTALLATION.md)
- [A7 API](https://github.com/linker-bot/linkerbot-arm-python-sdk/blob/main/docs/zh/src/reference/a7/README.md)
- [A7lite API](https://github.com/linker-bot/linkerbot-arm-python-sdk/blob/main/docs/zh/src/reference/a7lite/README.md)
- [P7 API](https://github.com/linker-bot/linkerbot-arm-python-sdk/blob/main/docs/zh/src/reference/p7/README.md)
- [H75 API](https://github.com/linker-bot/linkerbot-arm-python-sdk/blob/main/docs/zh/src/reference/h75/README.md)
- [CAN 接口](https://github.com/linker-bot/linkerbot-arm-python-sdk/blob/main/docs/zh/src/reference/can.md)
- [CAN 后端选择与故障恢复](https://github.com/linker-bot/linkerbot-arm-python-sdk/blob/main/docs/TRANSPORT.md)
- [反馈新鲜度与轻量状态接口](https://github.com/linker-bot/linkerbot-arm-python-sdk/blob/main/docs/FEEDBACK.md)
- [ROS2 接入](https://github.com/linker-bot/linkerbot-arm-python-sdk/blob/main/docs/ROS2.md)
- [从旧 SDK 迁移](https://github.com/linker-bot/linkerbot-arm-python-sdk/blob/main/docs/MIGRATION.md)
- [版本变更](https://github.com/linker-bot/linkerbot-arm-python-sdk/blob/main/CHANGELOG.md)

开发、测试和贡献方式见[贡献指南](https://github.com/linker-bot/linkerbot-arm-python-sdk/blob/main/CONTRIBUTING.md)。
