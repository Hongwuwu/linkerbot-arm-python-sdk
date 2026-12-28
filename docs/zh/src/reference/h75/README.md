# H75 机械臂

H75 为七自由度机械臂，使用 CAN 通信和 IQ24 大端编码。
本实现来源于完整 SDK 的 `feat/h75_arm@9041b05`，接入独立 SDK 的通信、轮询和运动管理。
H75 系列的自动发现结果默认为标准 H75。已知设备为 Pro 时，请直接使用 [H75 Pro](#h75-pro) 接口。

## 快速开始

先按[安装指南](../../../../INSTALLATION.md)安装 SDK 与运动学依赖，
完成 [CAN 配置](../can.md)。H75 使用经典 CAN，波特率为 1 Mbps。

```python
from linkerbot_arm import H75, PollingPlan

with H75(side="left", interface_name="can0") as arm:
    arm.start_polling(PollingPlan(joint_state_hz=300, temperature_hz=0.5))
    print(arm.get_angles())       # 关节 rad
    print(arm.get_currents())     # 电流 A
    print(arm.get_pose())         # TCP 位姿
```

构造会检查七个电机并读取初始状态，不自动启动轮询、使能、松闸或标零。
导入 `H75` 不加载 Pinocchio；创建 H75 或独立运动学模型时需要 Pinocchio。

| 构造参数 | 默认值 | 说明 |
| --- | --- | --- |
| `side` | 必填 | `"left"` 或 `"right"` |
| `interface_name` | 必填 | 如 `"can0"` 或 `"PCAN_USBBUS1"` |
| `interface_type` | `"socketcan"` | python-can 接口类型；PCAN 使用 `"pcan"` |
| `tcp_offset` | `[0.0, 0.0, 0.0]` | 相对末端 link 的 XYZ 平移，单位 m |
| `world_frame` | `"urdf"` | `"urdf"` 或 `"maestro"` |
| `motor_configs` | `None` | 仅关键字参数；7 个 `H75MotorConfig`，省略时使用来源分支默认值 |

CAN ID：左臂 `61–67`，右臂 `51–57`，按 J1–J7 排列；Python 列表索引为 `0–6`。
七个电机共用一条原生 CAN 连接，无需额外配置。
队列与关闭说明见[通信管理](../../../../TRANSPORT.md)。

## 控制模式与抱闸

| SDK 模式 | H75 模式值 | 用途 |
| --- | --- | --- |
| `ControlMode.PP` | `0x06` | 驱动 S 曲线位置模式；回零与点位运动 |
| `ControlMode.CSP` | `0x03` | 普通位置模式；由主机提供流式目标，无驱动轨迹规划 |

`enable()` 默认选择 PP；显式选择过 CSP 时再次使能仍使用 CSP。H75 不支持 MIT。
切换模式需要先失能，运动中或电机已使能时会抛出 `StateError`。

第 1、2 关节带抱闸：SDK 逐个使能电机，并通过新的 `0x2B` 查询确认已使能；
分别确认 J1/J2 后，才发送对应关节的松闸指令；其他轴缺少反馈不会回退正常轴。
若 J1/J2 已使能，但本次会话缺少有效的松闸发送记录，再次调用 `enable()` 时会在核对模式后读取该轴的实测角度，
以该位置覆盖旧目标，复查仍已使能后才补发松闸，不重复使能已使能的关节。拿不到实测位置或使能确认时只警告，该轴继续等待松闸。
失能时先发抱闸指令，再发七关节失能指令。其他五关节不发送抱闸指令。
模式、使能、抱闸等生命周期开关等待实际发送回执，单帧发送超时或失败直接报错。
未开始发送的超时命令会过期，已在发送中的帧无法撤回。发送完成和使能状态读回仍不代表抱闸机械动作已完成。
原生后端支持该路径；自定义底层 dispatcher 必须提供受确认的发送能力，SDK 不会把普通入队当作发送成功。

## 生命周期与异常

| 方法 | 行为 |
| --- | --- |
| `enable()` | 逐轴确认，缺失反馈仅警告并继续，保留正常轴；七轴已使能且 J1/J2 已发松闸时，只读取状态与模式。发送或配置失败仍报告错误，详见[状态读取](state.md) |
| `disable()` | 取消后续运动提交，先抱闸再失能；抱闸发送失败时不发送该关节失能；继续处理其他关节并报告错误 |
| `reset_error()` | 向各电机发送清错指令 |
| `set_angles(angles)` | PP / CSP 下提交一个七轴位置目标，要求七轴已使能且 J1/J2 已发送松闸，单位 rad |
| `emergency_stop()` | 锁住运动并取消待发目标；尝试保持新鲜实测位置，保留轮询和使能 |
| `resume()` | 检查七轴使能、反馈新鲜、J1/J2 已发送松闸和已有的保持位置发送结果，再解除软件停止；不发送新的电机命令 |
| `home()` | 移动到七个零角度，支持 PP / CSP；不是标零 |
| `home_cancellable(cancel_event)` | 可取消等待的回零；停止电机仍需调用停止或失能 |
| `calibrate_zero()` | 要求失能且无 SDK 运动；发送标零和保存指令，会改变 EEPROM |
| `save_params()` | 无 SDK 运动时向各电机发送保存命令，不自动读回验证 |
| `close()` | 先拒绝新命令，等待已有规划/运动及参数恢复，再停止轮询并关闭连接；失败可重试，不自动失能 |

使用 `with` 自动关闭连接；运动结束或异常时仍应按实际需求显式失能。
连接中途失败会清理后台任务和通信连接。通信错误按 `CANError`、`TimeoutError` 传播；
构造参数错误使用 `ValueError` / `ValidationError`，未响应关节使用 `StateError` 并包含左右臂、关节及 CAN ID。

## 功能模块

- [运动控制](motion.md)：PP、CSP、回零、轨迹与停止
- [运动学](kinematics.md)：坐标系、关节限位、FK/IK
- [状态读取](state.md)：电流、速度、温度及缓存含义
- [参数配置](config.md)：减速比、固件速度补偿、独立减速度与标零工具

关闭等待期间仍可急停或失能；取消不代表规划线程已经退出，SDK 会等其清理完成。
关闭期间发生的轨迹恢复错误会向关闭调用方报告。不要从正在执行该机械臂轨迹的回调内调用 `close()`，应在该调用返回后关闭。

## H75 Pro

H75 Pro 与 H75 的协议和关节 ID 相同，无法通过探测区分。即使已经扫描到设备，
也需要显式调用 `H75Pro(candidate.side, candidate.channel)`。直接指定总线的示例：

```python
from linkerbot_arm import H75Pro

with H75Pro("left", "can0") as arm:
    print(arm.get_motor_turns())  # 七轴电机转数
    print(arm.get_angles())       # 七轴关节角，rad
    print(arm.read_feedback().currents_a)  # 主动读取一组电机反馈
    print(arm.get_snapshot().angles)       # 不发包，读取缓存
    print(arm.get_diagnostics())  # 使能、模式、温度、电压、电流量程及报警原值
```

按原方式安装配套的 Arm 和 Transport 包。构造函数要求原生 Pro 控制修订版至少为 2，
混装旧扩展会在打开总线前报错。构造函数不写驱动。
左右臂七轴默认减速比均为 +100，直接使用驱动零位，不再额外扣除 J2 软件偏置。
原先依赖软件补偿的设备请显式提供本机零偏。可在构造时或通过 `set_calibration()`
分别传入 `motor_turns_per_joint_turn` 和 `motor_zero_turns`，按 J1–J7 排列；省略的数组沿用当前值。
标定仅对本次连接生效。测量速度沿用 H75 的 6000 RPM 满量程，电流初值为 45 A，读取诊断后按各轴实际量程换算。

### 状态与轮询

`get_snapshot()` 与标准 H75 一样返回 `ArmSnapshot`。首个完整样本到达前字段为 None。
`start_polling(PollingPlan(joint_state_hz=100))` 后可用 `wait_for_snapshot(previous, timeout=0.5)` 等待更新。
快照等待不占用运动锁，也不排在并发诊断或目标下发之后。连接关闭会唤醒等待者并返回断开状态。
如需原始电机转数、归一化速度和电流，使用 `read_feedback(timeout_s=0.5)`。

只轮询电流或温度时，使用 `get_currents()` 或 `get_temperatures()` 读取各轴最新值，不必等待整臂快照。
这两个接口和 `get_velocities()` 会复用对应轮询通道最近 0.5 秒内的反馈，未开启该通道或数据缺失时主动查询。
单独读取电机温度不会触发整组诊断。`get_enable_state()` 默认重新查询七轴使能、模式和报警，
`get_enable_state(refresh=False)` 只查缓存；可从每个关节的 `motion_blocked_by` 了解阻止运动的原因。

### 使能、停止与恢复

`enable()` 默认使用 CSP；需要驱动规划时使用 `enable(mode=ControlMode.PP)`。
两种模式都保持七轴当前位置，确认进入指定模式并使能后松闸，随后再次检查使能状态。
单独调用 `set_control_mode()` 不改变下一次 `enable()` 的默认值。
`reset_error()` 逐轴清错并回读报警，仍有报警时抛出异常，不自动使能或恢复运动。
新增接口需要配套的原生构建。旧版修订 2 仍可使用默认 CSP，使能时显式指定 PP 不会降级成 CSP。
`disable()` 先发送七轴抱闸，等待 150 ms 后才失能并读回状态；超时预算不足时会报错。
`lock_brakes()`、`release_brakes()`、`stop()` 和失能时的 `set_control_mode()` 都需显式调用。
`lock_brakes()` 或 `disable()` 的预算不超过 150 ms 时，在发包前拒绝，不影响后续急停保位。
抱闸过程中若不能确定是否已部分写入，后续停止会重新请求抱闸；发送完成不表示物理抱闸已到位。
失能或关闭可打断进行中的使能。尝试过使能或松闸的连接在关闭时负责停机；只读连接关闭不会写驱动。
若关闭时抱闸发送或失能反馈未确认，连接仅保留清理能力，请在同一对象上重试 `close()`。

`stop()` 取消当前运动。`emergency_stop()` 还会在 C++ 设备上锁存软件停止。
全轴失能且手动松闸时，前者保留松闸，后者请求七轴抱闸。
已松闸且至少一轴使能时，两种停止都先确认七轴全部使能、位置模式一致、无报警且位置反馈新鲜。
若仅部分轴使能或无法确认保位，SDK 会请求七轴抱闸并报告错误，不会直接写入全臂位置。
停止超时后，若 `motion_blocked_by="stop_unconfirmed"`，即使重试保位成功且仍显示
`enabled=True`，`motion_ready` 也为假。需先成功执行 `disable()`，再按正常步骤恢复。
停止时仍在读取目标、加载模型或准备规划的旧调用，即使稍后恢复也不会重新获得发送资格。
恢复前等待当前运动任务退出，通过 `read_feedback()` 或轮询取得新鲜完整反馈，再调用 `resume()`。
它会重新查询使能、位置模式和报警，检查松闸记录。状态不满足时抛出 `StateError` 并保留锁停；
成功后需重新提交目标，不回放旧命令。

### 驱动标零

`home()` 移动至已有零位，`set_calibration()` 只修改本连接的换算参数，
`calibrate_zero(timeout_s=3.0)` 将当前位置写为七轴驱动零位并保存。
在机械零位固定整臂，先调用 `disable()` 完成七轴抱闸和失能。标零由原生 SDK
检查使能与抱闸记录、清错、检查报警并复核位置稳定性（间隔 100 ms，变化不超过 0.001 电机转）。

标零沿用现场 H75 / Pro Web 流程，每轴单次发送一字节 `87`，随后单次发送 `0D` 保存。
厂商协议表把 `0x87` 列为 2 字节 Home 值；此处采用现场实现的命令格式，
不将其视为所有固件的通用格式。等待 300 ms 后再次核对稳定性与原始位置，
位置寄存器 `06` 读回的绝对值须不超过 0.02 电机转，联合反馈 `94` 还会复核
同一范围（允许一个 IQ16 量化步长）。成功后保留减速比、清除本次连接的软件零偏。
即时回读不能证明掉电保持，本次仅用虚拟总线验证，未做实机断电复核。

可传入 `cancel_event` 在进入事务前撤销操作；事务开始后使用 `emergency_stop()`
打断。已发送的写入无法撤销。若报告标零结果未确认，需先核对各轴原始位置，不要直接重试。

### 运动与坐标系

PP 模式下，`set_velocities(velocities)` 接受七个关节速度（rad/s），
`set_accelerations(accelerations)` 同时写入加减速度（rad/s²），
`set_decelerations(decelerations)` 可单独覆盖减速度。按 J1 至 J7 排列，
方向相反的关节仍传正的速率。CSP 不使用这些驱动参数。

`set_angles()` 和 `set_joint_angles()` 只补查目标轴缺失或超过 0.5 秒的使能、模式和报警反馈。
不能确认时不发送目标。设置 `max_target_age_s` 后，从调用开始到发送准入共用一个预算，
包括等待诊断和补查状态的时间；准入超时抛出 `TimeoutError`，未入队的目标不计入队列统计。

`move_j(angles)` 和 `move_l(pose)` 默认等待 CAN 发送完成。`get_position_replies()` 提供可选的 `0A` 回包，
不表示关节已到位。未开启轮询时也会非阻塞地读取已入队的回包；其他操作占用接收通道时返回缓存。
异步运动失败后，即使先调用 `close()`，仍可通过 `wait_motion_done()` 获取该错误。
仅因主动关闭而取消运动时，等待正常结束；轴报警、超时或抱闸结果未确认仍按故障处理。
轨迹执行中每 100 ms 错峰查询七轴的使能（2B）、报警（FF）和模式（55），
每臂每秒包含 70 个模式查询及相应回复。任一轴的任一项反馈超过三个周期未更新，
SDK 就会中止轨迹并请求抱闸。收到非位置模式反馈时撤销未领取的目标。
原生接收观察器在分发前记录模式变化。即使诊断占用读取通道，或模式紧接着切回，
也会阻止尚未领取的保位和轨迹目标，并在报告轨迹成功前复核。两次查询间未上报的变化无法识别。
已交给驱动的帧仍可能发出。规划阶段用尽预算按 `TimeoutError` 报告。
左右臂 MoveJ 的 `max_velocity` 和 MoveL 的 `joint_max_velocity` 均以驱动换算上限和 URDF
关节上限中的较小值为准（J3、J4 为 1.83 rad/s，其余轴为 3.14 rad/s）。超过上限时拒绝请求。
为减少制动阶段因调度抖动引起的长间隔，MoveJ 在 40 Hz 规划时预留 2% 的减速度余量，
可能多出轨迹点。单步运动、额外轨迹点会超出数量或时间预算时，沿用原曲线。
若晚到后距离下次允许发送还需等待超过 12.5 ms，MoveJ 尝试在原关节直线上同步调整七轴进度。
调整后的点不得达到下一规划点，单轴相邻目标不超过一电机转，按实际间隔复核原速度及加减速度限制。
终点和 MoveL 的逆解点不调整。无法按上述条件继续时，中止轨迹、请求抱闸并报告错误。
25 ms 是标称周期，不是最大间隔保证。
即使指定 `current_angles` 和 `current_pose`，MoveL 的起始关节位置和首段限速仍以实测角度为准。

`get_kinematics()` 加载从双臂总装 `7axis_two_Narm` 提取的左右臂模型。
默认 `world_frame="urdf"` 的 TCP 以本侧肩轴中心为原点，沿用 CAD 坐标轴。
现场网页的 TCP 原点相同，位置和姿态均绕 X 轴旋转 +90°，位置对应 `(x, y, z) → (x, -z, y)`。
将网页位姿传给 SDK 的 `move_l()` 前需要做逆旋转，无需叠加肩距。

### 双臂并发

双臂各用一个实例。下例只查询；`move_both()` 供调用方在两侧已使能后传入各自的目标角度。

```python
from linkerbot_arm import H75Pro

def move_both(left, right, left_target, right_target):
    left.move_j(left_target, blocking=False)
    right.move_j(right_target, blocking=False)
    left.wait_motion_done()
    right.wait_motion_done()

with H75Pro("left", "can0") as left, H75Pro("right", "can1") as right:
    print(left.get_angles(), right.get_angles())
```

两臂可并发，但不承诺同一时刻启动或到达。`wait_motion_done()` 会报告异步失败。同一臂忙时拒绝新轨迹。
`move_j`、`move_p` 支持标量或七轴的 `max_velocity`、`acceleration`、`deceleration`。
`move_l` 沿用 H75 的线速度、角速度、加速度及 `joint_*` 参数，`get_last_move_l_plan()` 返回实际规划摘要。
`set_angles()` 替换尚未开始的整臂目标，`set_joint_angles({3: angle})` 仅更新 J3。
可使用 `set_motion_queue_policy(max_target_age_s=...)` 和 `get_motion_health()` 设置过期策略和检查发送回执。
