# LinkerBot Arm Python SDK

English | [简体中文](https://github.com/linker-bot/linkerbot-arm-python-sdk/blob/main/README_zh.md)

All five models use the same native CAN transport without additional configuration.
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
CAN transmit ID. A7, H75, H75 Pro and P7 use IDs 51–57 (right) or 61–67 (left). P7 also
uses `0x600 + motor ID` for J6 and J7. A7lite uses only extended frames.

Python SDK for **A7, A7lite, P7, H75 and H75 Pro** robotic arms, with joint control, feedback and
forward/inverse kinematics. Requires Python 3.10+. Install `linkerbot-arm` and import `linkerbot_arm`.

## Installation

Install the SDK in a Python 3.10+ virtual environment:

```bash
python -m pip install "linkerbot-arm[kinetix]"
```

pip also installs Transport. A matching Transport wheel needs no local
compiler or C++ source checkout. To install version 2.1.0 from local files,
put the matching Arm and Transport wheels in `./wheels`:

```bash
python -m pip install --find-links ./wheels "linkerbot-arm[kinetix]==2.1.0" "linkerbot-transport==2.1.0"
python -m pip check
```

See the [installation guide](https://github.com/linker-bot/linkerbot-arm-python-sdk/blob/main/docs/INSTALLATION.md) for environment configuration.

A7, A7lite, P7 and H75 require Pinocchio at construction. H75 Pro loads it on
first use of kinematics. The current validation baseline is 4.1.0.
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
During `enable()`, A7 and P7 verify each drive's mode before admitting targets.
Already active drives with the requested mode are not rewritten or re-enabled.
P7 checks the wrist Flash mode without writing it again. See [enable feedback](https://github.com/linker-bot/linkerbot-arm-python-sdk/blob/main/docs/ENABLE_STATE.md).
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

### H75 Pro

H75 and H75 Pro have identical discovery replies. `discover_arms()` reports
`h75` and `candidate.create_arm()` opens a standard H75. For a known Pro,
explicitly use `H75Pro(candidate.side, candidate.channel)` or specify the bus:

```python
from linkerbot_arm import H75Pro

with H75Pro(side="left", interface_name="can0") as arm:
    print(arm.get_angles())
    print(arm.read_feedback().motor_turns)
    print(arm.get_snapshot().currents)
    print(arm.get_diagnostics())
```

Use matching Arm and Transport wheels with Pro control revision 2 or newer.
H75Pro rejects older native controls before opening a bus. Install both
packages together using the usual pip command. A read-only connection sends
no drive writes. The Pro defaults to +100 turns per joint revolution and uses
the drive zero directly on every joint, including J2. An installation that
previously relied on a software offset must now supply `motor_zero_turns`
explicitly. Both that array and `motor_turns_per_joint_turn` apply per connection.
`get_snapshot()` reads the cache; `read_feedback()` requests a complete sample.
Use `get_currents()` and `get_temperatures()` for independent sensor polls.
`enable()` defaults to CSP. Use `enable(mode=ControlMode.PP)` for drive-side
speed profiles. Both modes hold all seven positions and verify drive feedback
before and after brake release. In PP, use `set_velocities()`, `set_accelerations()`
and `set_decelerations()` as on H75. `reset_error()` clears and checks alarms
without resuming motion. These new operations require the paired native build.
`calibrate_zero()` saves the drive zero, unlike `home()` which moves to it.
After a confirmed calibration the current session drops software offsets
and keeps its gear ratios. See the [H75 Pro procedure](https://github.com/linker-bot/linkerbot-arm-python-sdk/blob/main/docs/zh/src/reference/h75/README.md#h75-pro)
for the firmware-specific command format and readback limits.
`disable()` can interrupt enable and locks all seven
brakes before disabling the drives. `emergency_stop()` latches the stop in
C++. With fresh joint feedback, `resume()` checks drive status, modes, alarms
and brake release before accepting new targets. It never replays old targets.
MoveL uses measured joint positions for planning and the initial rate limit.
MoveJ and MoveL monitor each drive's enable, alarm and mode every 100 ms.
The native receive observer invalidates pending holds and stream targets
on a reported mode change, even if the mode changes back during diagnostics.
After a stop timeout, `motion_blocked_by="stop_unconfirmed"` requires a
confirmed `disable()` before new motion, even if a second hold succeeds.
Planning expiry raises `TimeoutError`. A stop also cancels targets still
being prepared when it was requested, even after `resume()`.
With the brakes released, a partial enable or an unconfirmed hold requests
all seven brake locks and reports an error. With all drives disabled,
`emergency_stop()` requests all seven locks; `stop()` preserves manual release.
If `close()` reports an unconfirmed shutdown, retry it on the same object.
That connection no longer accepts motion.

`get_kinematics()` loads the bundled left or right `7axis_two_Narm` chain.
In the default URDF frame the TCP is relative to the selected shoulder.
The site console rotates positions and orientations by +90° about X, mapping
`(x, y, z)` to `(x, -z, y)`. Invert this rotation before using console
poses with `move_l()`; do not add shoulder spacing.

With `H75Pro`, target age includes status refresh and queueing. A cached
`0A` reply is diagnostic only. Call `wait_motion_done()` to observe a failed
asynchronous move, even after close. For all models, `inverse_kinematics_result()`
reports non-convergence in the result; invalid input still raises an exception.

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
