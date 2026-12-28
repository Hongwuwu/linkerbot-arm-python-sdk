# 安装与环境配置

文档按四组阅读：[快速开始](zh/src/quick_start.md)、[连接设备](zh/src/reference/can.md)、[设备功能](zh/src/quick_start.md#models)、[补充说明](TRANSPORT.md)。设备功能中先选择型号，再进入该型号的运动控制、配置、状态和运动学章节。

SDK 需要 Python 3.10+、NumPy 1.24+、SciPy 1.10+、Pydantic 2.x，
以及 `linkerbot-transport[can]`。A7、A7lite、P7、H75 构造时均需要 Pinocchio。
H75 Pro 读取原始位置和诊断时无需 Pinocchio，首次使用运动学时才加载。原版 2.0.0
不含 Pro 支持，使用 Pro 时请同时安装带该功能的 Arm 和 Transport 包。
同版本号的开发包也可能来自不同构建。若提示 `native H75 Pro control revision 2`，
请安装同一批构建的两个 wheel；这里的修订号指原生控制能力，不是 pip 版本号。
A7 Lite 需要包含 `mit_axis_limits` 和 `mit_axis` 的逐轴编解码扩展。缺少这项能力时，
SDK 会在连接 A7 Lite 前提示更新配套 Transport，不会套用腕关节量程，也不影响
其他型号的导入。已安装同版本旧开发包时，请在新虚拟环境中安装同批 wheel。
这些是通用 SDK 的最低依赖；当前运动学验证基线为 Pinocchio 4.1.0。

## 独立 Python 环境

以下是安装 PyPI Pinocchio 的独立环境路线。在未加载 ROS2 `setup.bash` 的终端中，
创建并激活环境：

```bash
python3 -m venv .venv
source .venv/bin/activate
```

用于 PyPI Pinocchio 的独立 venv 仍会读取终端已有的 `PYTHONPATH` 和动态库搜索路径；已加载的 ROS 环境可能
让 Python 3.13 误读 Jazzy 的 Python 3.12 扩展。安装后检查下面的解释器和模块路径。

在支持的平台上执行以下命令。pip 会自动安装配套的 Transport wheel，不需要 SSH、C++ 源码或编译器。

```bash
python -m pip install "linkerbot-arm[kinetix]"
```

从本地文件安装 2.1.0 时，将配套的 Arm 和 Transport wheel 放在 `./wheels`，改用：

```bash
python -m pip install --find-links ./wheels "linkerbot-arm[kinetix]==2.1.0" "linkerbot-transport==2.1.0"
```

`kinetix` extra 声明 `pin>=4.1.0`，Python 模块名为 `pinocchio`；它只负责 pip 安装依赖，
不启用或禁用 SDK 的运动学功能。
如果环境已提供兼容的 Pinocchio，省略命令中的 `[kinetix]`，安装基础包。
如果已有库来自 ROS APT，且 Python 与该 ROS 发行版匹配，可先加载对应 `setup.bash`，
再使用能读取这些系统包的环境安装基础 SDK；具体方法见 [ROS2 接入](ROS2.md)。
Windows 使用 Conda 的 `pinocchio` 包，并在相同环境中安装基础 SDK。

独立 Python 环境的 PyPI Pinocchio 4.1.0 依赖 cmeel-boost 1.90，后者要求 NumPy >=2。
该组合可与匹配的 SciPy 一起使用；不要将 ROS 的 NumPy 1.x 部署约束用于 `[kinetix]` 安装。
`constraints/ros2.txt` 保留已测的 NumPy 1.x、SciPy <1.14 范围，
`constraints/ros-jazzy.txt` 固定已验证的 Jazzy 部署版本；它们均不改变通用 SDK 的最低依赖。

## 从源码开发

仅修改 Arm Python 时也可使用预编译的 Transport wheel。在 Arm 仓库根目录运行：

```bash
python -m pip install --find-links ./wheels -e ".[kinetix]"
```

[requirements/transport.txt](../requirements/transport.txt) 供需要单独安装 Transport 的脚本使用，
版本范围与项目依赖一致（`>=2.1.0,<3`）。无需强制重装或跳过依赖检查。
需要一并修改 C++ 时，先按配套 Transport 仓库的源码指南准备相同版本的原生依赖，
再运行 `python -m pip install -e "../linkerbot-transport[can]" -e ".[kinetix]"`。
2.1 开发版不能复用 2.0.0 的 Transport 原生扩展。构建输入以配套的源码提交为准，不按跨仓同名标签推断兼容性。

## 检查安装

以下命令不连接 CAN：

```bash
python - <<'PY'
import sys
from importlib.metadata import version
print("Python:", sys.version, sys.executable)
import numpy, scipy, pinocchio, linkerbot_arm, linkerbot_transport
for module in (numpy, scipy, pinocchio):
    print(module.__name__, module.__version__, module.__file__)
for name, module in (("linkerbot-arm", linkerbot_arm), ("linkerbot-transport", linkerbot_transport)):
    print(name, version(name), module.__file__)
PY
python -c "from linkerbot_arm.arm.kinetix import ArmKinetix; print(ArmKinetix.from_builtin('a7', 'left').forward_kinematics([0.0] * 7))"
python -m pip check
```

A7、A7lite、P7、H75 和 H75 Pro 的左右 URDF 均随安装包提供，无需设置额外资源路径。
完成安装后，按 [CAN 接口配置](zh/src/reference/can.md)连接硬件。
内置 CAN 统一使用原生后端，无需额外配置。详见[通道与故障恢复](TRANSPORT.md)。

开发者可用 `python -I tools/check_public_wheel.py ./wheels` 核对 Arm wheel 中的 Python 文件、类型标记和十份七轴 URDF。普通 CI 的打包检查不等于 Arm 运行验收。受信任的 Linux x64 构建使用六仓固定提交，在安装完整 wheel 后运行正解、Arm 离线套件和 H75 Pro／O6B 共线测试。测试无需连接实机。

## 与 hand SDK 共用环境

Arm 和 Hand 共用 Transport，应一起升级到 2.x。可用
`python -m pip install "linkerbot-arm[kinetix]" linkerbot-hand`。
从本地安装 2.1.0 时，将配套的 Hand wheel 也放进 `./wheels`，在本地 wheel 安装命令末尾追加
`"linkerbot-hand==2.1.0"`。
安装后运行 `python -m pip check`，并确认 `linkerbot_arm`、`linkerbot_hand` 都能导入。
