# LinkerBot Arm Python SDK

English | [简体中文](https://github.com/linker-bot/linkerbot-arm-python-sdk/blob/main/README_zh.md)

All four models use the same native CAN transport without additional configuration.
Python constructors, commands and polling APIs stay the same.

Complete discovery first. Within a process, matching channel settings share
one handle, reader and writer. Closing one device leaves the other connected.
C++ schedules arm feedback queries, P7 wrist watchdog holds and preloaded
SDK position trajectories on the shared writer. At 100 Hz or higher, A7,
A7lite and P7 use each axis slot for a position frame or a feedback query.
H75 keeps separate read and write slots. The Transport wheel exposes a shared
C++ `ArmDevice` runtime: it owns the model layout, route, drive protocols,
startup checks, feedback cache and polling cycle. This includes A7lite mixed MIT/PP/CSP
targets, configured P7 wrist gains and H75 per-axis scales. Python publishes
the API objects and handles application input. Standalone motor interfaces
still accept custom dispatchers.
Python scheduling, bus load and driver latency
can still affect observed intervals.
The native backend rejects a second device if the arm and hand share a standard
CAN transmit ID. A7, H75 and P7 use IDs 51–57 (right) or 61–67 (left). P7 also
uses `0x600 + motor ID` for J6 and J7. A7lite uses only extended frames.

Python SDK for **A7, A7lite, P7 and H75** robotic arms, with joint control, feedback and
forward/inverse kinematics. Requires Python 3.10+. Install `linkerbot-arm` and import `linkerbot_arm`.

## Installation

Install the SDK in a Python 3.10+ virtual environment:

```bash
python -m pip install "linkerbot-arm[kinetix]"
```

pip also installs Transport. A matching Transport wheel needs no local
compiler or C++ source checkout. To install version 2.0.0 from local files,
put the matching Arm and Transport wheels in `./wheels`:

```bash
python -m pip install --find-links ./wheels "linkerbot-arm[kinetix]==2.0.0" "linkerbot-transport==2.0.0"
python -m pip check
```

See the [installation guide](https://github.com/linker-bot/linkerbot-arm-python-sdk/blob/main/docs/INSTALLATION.md) for environment configuration.

All four models require Pinocchio at construction. The current validation baseline is 4.1.0.
The `kinetix` extra declares `pin>=4.1.0` for pip dependency installation. SDK kinematics
are available with the base package when compatible Pinocchio is already present;
install it with `python -m pip install linkerbot-arm`.
ROS2 environments should install the base package and compatible system Pinocchio.
See the [ROS2 guide](https://github.com/linker-bot/linkerbot-arm-python-sdk/blob/main/docs/ROS2.md) for the validated Jazzy combination and deployment lock.

## Quick start

[Configure CAN](https://github.com/linker-bot/linkerbot-arm-python-sdk/blob/main/docs/zh/src/reference/can.md), connect and power the arm, then run:

```python
from linkerbot_arm import A7

with A7(side="left", interface_name="can0") as arm:
    print(arm.get_angles())  # Seven joint angles in radians
    print(arm.get_pose())  # TCP pose
```

Replace `A7` with `A7lite`, `P7` or `H75` for other models, and use `side="right"` for a right arm.
Construction opens CAN, checks the motors and reads their initial state. The context manager closes the connection.

P7 provides seven-axis joint position control. J1–J5 use Profile Position (PP).
J6–J7 use P-T-M internally to track position targets, with torque feedforward set to 0 N·m by default.
`get_torques()` returns drive-reported joint torque in N·m. The arm SDK does not expose joint torque control
or end-effector force control.

When creating a P7 instance, the SDK checks the P-T-M mode of J6–J7. If it needs to change the mode,
it enters Rest, writes and saves the Flash mode, then verifies the readback.
Set velocity and acceleration explicitly before moving. See the [P7 reference](https://github.com/linker-bot/linkerbot-arm-python-sdk/blob/main/docs/zh/src/reference/p7/README.md).

P7 `move_j()` and `move_p()` use host-side joint acceleration/deceleration profiles.
External `_set_angles()` commands are velocity- and acceleration-limited: the first cycle holds
feedback positions, and periodic input is required to approach the target. `blocking=False`
still sends the complete host trajectory synchronously. A7lite software stops remain latched
until explicit `enable()` or successful PP `home()` recovery; cancellation or failure keeps the stop.
PP/CSP hold zero speed limits and replace pending targets with cached feedback; MIT holds use
at least Kp=20 and Kd=1. These commands do not confirm a physical stop.
`close()` waits for motion parameter restoration before closing CAN and does not disable motors.
P7 `move_l()` constrains the TCP path and does not guarantee per-joint profile limits near singularities.
See the [behavior migration notes](https://github.com/linker-bot/linkerbot-arm-python-sdk/blob/main/docs/MIGRATION.md#运动与停止行为).

H75 supports PP/CSP and brakes on joints 1/2. Use `get_currents()` for amperes;
torque conversion is unavailable. Check the upstream scaling defaults against your motor and firmware.

## Documentation

- [Installation](https://github.com/linker-bot/linkerbot-arm-python-sdk/blob/main/docs/INSTALLATION.md)
- [A7 API](https://github.com/linker-bot/linkerbot-arm-python-sdk/blob/main/docs/zh/src/reference/a7/README.md)
- [A7lite API](https://github.com/linker-bot/linkerbot-arm-python-sdk/blob/main/docs/zh/src/reference/a7lite/README.md)
- [P7 API](https://github.com/linker-bot/linkerbot-arm-python-sdk/blob/main/docs/zh/src/reference/p7/README.md)
- [H75 API](https://github.com/linker-bot/linkerbot-arm-python-sdk/blob/main/docs/zh/src/reference/h75/README.md)
- [CAN](https://github.com/linker-bot/linkerbot-arm-python-sdk/blob/main/docs/zh/src/reference/can.md)
- [Feedback freshness and lightweight state reads](https://github.com/linker-bot/linkerbot-arm-python-sdk/blob/main/docs/FEEDBACK.md)
- [ROS2](https://github.com/linker-bot/linkerbot-arm-python-sdk/blob/main/docs/ROS2.md)
- [Migration from the legacy SDK](https://github.com/linker-bot/linkerbot-arm-python-sdk/blob/main/docs/MIGRATION.md)
- [Changelog](https://github.com/linker-bot/linkerbot-arm-python-sdk/blob/main/CHANGELOG.md)

See [CONTRIBUTING](https://github.com/linker-bot/linkerbot-arm-python-sdk/blob/main/CONTRIBUTING.md) for development and testing.
