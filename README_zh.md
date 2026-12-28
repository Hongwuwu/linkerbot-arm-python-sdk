# LinkerBot Arm Python SDK

[English](https://github.com/linker-bot/linkerbot-arm-python-sdk/blob/2.1.0/README.md) | 简体中文

用于 **A7、A7lite、P7、H75、H75 Pro** 机械臂的 Python SDK，支持关节控制、状态读取和正逆运动学。
A7lite 支持 MIT/CSP、逐关节模式与混合控制，见 [控制模式](https://github.com/linker-bot/linkerbot-arm-python-sdk/blob/main/docs/zh/src/reference/a7lite/README.md#控制模式)。
Python 3.10+；发行包名为 `linkerbot-arm`，导入名为 `linkerbot_arm`。
五款机械臂的内置 CAN 通道统一使用 C++ Transport，原有 Python 构造、控制和轮询调用不变。
无需设置后端环境变量。

请先完成探测，再打开臂和手。同一进程内通道配置一致时共用一个句柄、读线程和写线程。
关闭一个设备不会断开另一个。C++ 负责反馈轮询、P7 腕部心跳保持和预装的 SDK 位置轨迹调度。
联合反馈达到 100 Hz 时，A7、A7lite 和 P7 的每轴时隙用于发位置帧或补读，H75 读写时隙独立。
配套 Transport 安装包内的 C++ `ArmDevice` 统一管理型号布局、路由、驱动协议、启动检查、反馈缓存和轮询，
包括 A7lite 的 MIT/PP/CSP 混合目标、P7 腕部增益和 H75 逐轴换算。
Python 发布接口对象并接收应用输入。独立电机接口继续支持自定义 dispatcher。
实际观测间隔仍受 Python 调度、总线负载和驱动延迟影响。
若臂手的标准帧发送 ID 冲突，原生后端会拒绝打开后接入的设备。
A7、H75、H75 Pro 和 P7 的右臂使用 51–57，左臂使用 61–67。P7 的 J6、J7 还会使用
`0x600 + 电机 ID`。A7lite 仅使用扩展帧。

## 安装

在 Python 3.10+ 虚拟环境中安装：

```bash
python -m pip install "linkerbot-arm[kinetix]"
```

pip 会同时安装 Transport。有匹配平台的 Transport wheel 时，无需本地编译或准备 C++ 源码。
从本地文件安装 2.1.0 时，将配套的 Arm 和 Transport wheel 放在 `./wheels`，执行：

```bash
python -m pip install --find-links ./wheels "linkerbot-arm[kinetix]==2.1.0" "linkerbot-transport==2.1.0"
python -m pip check
```

详细环境配置见[安装指南](https://github.com/linker-bot/linkerbot-arm-python-sdk/blob/main/docs/INSTALLATION.md)。

A7、A7lite、P7、H75 构造时需要 Pinocchio，H75 Pro 首次使用运动学时加载。当前验证基线为 Pinocchio 4.1.0。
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
A7 和 P7 的 `enable()` 逐轴读取模式，已使能且模式匹配的轴不重复设置或使能。P7 腕轴此时只读 Flash，详见[使能状态](https://github.com/linker-bot/linkerbot-arm-python-sdk/blob/main/docs/ENABLE_STATE.md)。
运动前须显式设置速度和加速度，详见 [P7 API](https://github.com/linker-bot/linkerbot-arm-python-sdk/blob/main/docs/zh/src/reference/p7/README.md)。

P7 的 `move_j()` / `move_p()` 使用主机关节加减速轨迹；外部 `_set_angles()` 自动限速、限加速度，
首次调用保持反馈位置，需要持续周期输入才能趋向目标。`blocking=False` 仍同步发送整段轨迹。
A7lite 软件停止持续锁存，须显式调用 `resume()` 并成功后才能恢复。重新使能不会解除停止，调用 `home()` 前需先恢复。
`close()` 等待运动参数恢复后关闭 CAN，不自动失能。具体兼容变化见[迁移说明](https://github.com/linker-bot/linkerbot-arm-python-sdk/blob/main/docs/MIGRATION.md#运动与停止行为)。

H75 支持 PP/CSP 与前两关节抱闸，电流通过 `get_currents()` 返回，扭矩暂不可用。
默认缩放参数沿用上游已测试分支，使用前应核对型号与固件。

常用导入：

```python
from linkerbot_arm import A7, A7lite, P7, H75, H75Pro, ControlMode, Pose
from linkerbot_arm.arm import State, WayPoint
```

### H75 Pro

H75 与 H75 Pro 的探测应答相同。`discover_arms()` 统一返回 `h75`，`candidate.create_arm()` 默认连接标准 H75。
已知是 Pro 时，请显式调用 `H75Pro(candidate.side, candidate.channel)` 或手动指定总线：

```python
from linkerbot_arm import H75Pro

with H75Pro(side="left", interface_name="can0") as arm:
    print(arm.get_angles())
    print(arm.read_feedback().motor_turns)
    print(arm.get_snapshot().currents)
    print(arm.get_diagnostics())
```

按原方式安装配套的 Arm 和 Transport 包。H75 Pro 需要原生控制修订版 2 或更新版本；
若混装了旧控制扩展，构造时会在打开总线前报错。
Pro 七轴默认减速比均为 +100，直接使用驱动零位，不再额外扣除 J2 零偏。
原先依赖软件零偏的设备需显式传入 `motor_zero_turns`；该参数与减速比仅对本次连接生效。
`enable()` 默认 CSP；使用 `enable(mode=ControlMode.PP)` 时可按 H75 的方式设置速度、加速度及减速度。
`reset_error()` 清除并检查七轴报警，不自动恢复运动。新增接口需配套的原生构建。
`calibrate_zero()` 写入并保存七轴驱动零位；成功后清除本次连接的软件偏置并保留减速比。
`home()` 只移动至已标定的零位。命令格式与回读范围见下方接口文档。
单独轮询电流或温度时使用 `get_currents()`、`get_temperatures()`，不必等待整臂快照。
失能可打断使能；`emergency_stop()` 在 C++ 设备锁存停止，恢复后需重新发送目标。
默认零偏、停止与恢复、双臂并发运动和肩部坐标系详见 [H75 Pro 接口](https://github.com/linker-bot/linkerbot-arm-python-sdk/blob/main/docs/zh/src/reference/h75/README.md#h75-pro)。
轨迹中每 100 ms 错峰检查各轴使能、报警和模式。并发诊断时，收到模式变化后即使又切回，
仍会阻止尚未领取的保位或轨迹目标。若停止超时后显示 `stop_unconfirmed`，
需先通过 `disable()` 确认失能；重试保位成功不会解除该状态。
规划超时抛出 `TimeoutError`。停止前仍在准备的目标即使在恢复后也不会下发。
已松闸时，若仅部分轴使能或无法确认全臂保位，停止请求会尝试七轴抱闸并报告错误。
全轴失能且已手动松闸时，`emergency_stop()` 请求七轴抱闸，`stop()` 保留松闸。
若 `close()` 报告停机未确认，请在同一对象上重试关闭；此时不能继续运动。

H75 Pro 的目标时限包括状态刷新和排队时间，`0A` 回执只用于诊断。异步运动结束后可调用 `wait_motion_done()` 获取故障，关闭连接不会清除该错误。各型号的 `inverse_kinematics_result()` 将不收敛写入结果，参数非法仍抛出异常。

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
