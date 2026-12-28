"""Exercise installed Pro control on two virtual classic-CAN channels."""

import math
import threading
import time
from collections import UserDict
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
from uuid import uuid4

import can
import pytest
from linkerbot_transport import SendOutcome, _native
from linkerbot_transport.errors import DeviceFaultError

from linkerbot_arm import (
    CANError,
    ControlMode,
    H75Pro,
    PollingPlan,
    StateError,
    TimeoutError,
    ValidationError,
)

pytestmark = pytest.mark.usefixtures("native_cycle_timer")


@contextmanager
def drive_bus(side, start, *, acknowledge_targets, reply=None, channel=None):
    shared = channel is not None
    channel = channel or f"pro-control-{uuid4()}"
    first = 61 if side == "left" else 51
    ratios = [100, 100, -100, 100, 100, 100, 100]
    positions = [
        round(q * g / math.tau * (1 << 24)) for q, g in zip(start, ratios, strict=True)
    ]
    shutdown, fault, target_seen = (
        threading.Event(),
        threading.Event(),
        threading.Event(),
    )
    enabled = [False] * 7
    modes = [1] * 7
    writes = []

    def motor():
        while not shutdown.is_set():
            msg = peer.recv(timeout=0.025)
            if msg is None:
                continue
            i = msg.arbitration_id - first
            if shared and not 0 <= i < 7:
                continue
            assert not msg.is_fd and not msg.is_extended_id and 0 <= i < 7
            op, *args = msg.data
            if args:
                writes.append((i, bytes(msg.data)))
                if op == 0x07:
                    (modes[i],) = args
                elif op == 0x2A:
                    enabled[i] = args == [1]
                elif op == 0x0A:
                    if enabled[i]:
                        positions[i] = int.from_bytes(bytes(args), "big", signed=True)
                        target_seen.set()
                    if acknowledge_targets:
                        peer.send(
                            can.Message(
                                arbitration_id=msg.arbitration_id,
                                is_extended_id=False,
                                data=b"\x0a\x00",
                            )
                        )
                continue
            responses = {
                0x04: bytes(4),
                0x06: positions[i].to_bytes(4, "big", signed=True),
                0x94: (positions[i] >> 8).to_bytes(3, "big", signed=True) + bytes(4),
                0x2B: bytes((enabled[i],)),
                0x55: bytes((modes[i],)),
                0xFF: bytes((int(i == 6 and fault.is_set()), 0, 0, 0)),
                0x53: b"\x2d\x00",
                0x45: b"\xc0\x00",
                0x5F: b"\x18\x00",
                0x60: b"\x21\x00",
            }
            payload = responses.get(op)
            if reply is not None:
                payload = reply(i, op, payload)
            if payload is not None:
                peer.send(
                    can.Message(
                        arbitration_id=msg.arbitration_id,
                        is_extended_id=False,
                        data=bytes((op,)) + payload,
                    )
                )

    with can.Bus(interface="virtual", channel=channel) as peer:
        worker = threading.Thread(target=motor)
        worker.start()
        try:
            with H75Pro(
                side,
                channel,
                "virtual",
                motor_turns_per_joint_turn=ratios,
            ) as arm:
                yield arm, fault, target_seen, writes
        finally:
            shutdown.set()
            worker.join(timeout=1)
            assert not worker.is_alive()


@pytest.mark.parametrize("revision", [None, 1])
def test_pro_rejects_old_native_control_before_open(monkeypatch, revision):
    if revision is None:
        monkeypatch.delattr(_native, "arm_pro_control_revision")
    else:
        monkeypatch.setattr(_native, "arm_pro_control_revision", revision)
    with pytest.raises(StateError, match="control revision"):
        H75Pro("left", "pro-mixed-wheel", "virtual")


def test_pro_legacy_csp_still_works_without_pp_extension(monkeypatch):
    monkeypatch.delattr(_native.ArmDevice, "enable_pp", raising=False)
    with drive_bus("left", [0.0] * 7, acknowledge_targets=True) as (arm, _, _, writes):
        with pytest.raises(ValidationError):
            arm.enable(mode=ControlMode.MIT)
        with pytest.raises(StateError, match="matching full Transport"):
            arm.enable(mode=ControlMode.PP)
        assert not writes
        arm.enable()
        assert all(axis.mode == 3 and axis.enabled for axis in arm.get_diagnostics())


@pytest.mark.parametrize("side", ["left", "right"])
def test_pro_explicit_pp_uses_h75_drive_profiles(side):
    with drive_bus(side, [0.0] * 7, acknowledge_targets=True) as (arm, _, _, writes):
        arm.enable(mode=ControlMode.PP)
        assert all(axis.mode == 6 and axis.enabled for axis in arm.get_diagnostics())
        assert all(joint.motion_ready for joint in arm.get_enable_state().joints)
        writes.clear()
        with pytest.raises(ValidationError):
            arm.set_velocities([0.1] * 6 + [True])
        with pytest.raises(ValidationError):
            arm.set_accelerations([0.1] * 6)
        with pytest.raises(ValidationError):
            arm.set_decelerations([0.1] * 6 + [-0.1])
        arm.set_velocities([0.1] * 7)
        arm.set_accelerations([0.2] * 7)
        arm.set_decelerations([0.3] * 7)
        arm.get_diagnostics()  # receive after the submitted writes
        for axis in range(7):
            commands = [frame for joint, frame in writes if joint == axis]
            assert [frame[0] for frame in commands] == [0x1F, 0x20, 0x21, 0x21]
            # The fixture reverses J3. Speed settings are still positive.
            rates = [
                int.from_bytes(frame[1:], "big", signed=True) / (1 << 24)
                for frame in commands
            ]
            assert rates == pytest.approx(
                [0.05, 0.2 / math.tau, 0.2 / math.tau, 0.3 / math.tau], abs=1e-7
            )


def test_pro_reset_reads_back_alarm_and_does_not_resume():
    cleared = []

    def record(i, op, payload):
        if op == 0xFE:
            cleared.append(i)
        return payload

    with drive_bus("right", [0.0] * 7, acknowledge_targets=True, reply=record) as (
        arm,
        alarm,
        _,
        writes,
    ):
        arm.emergency_stop()
        alarm.set()
        with pytest.raises(CANError):
            arm.reset_error()
        assert sorted(cleared) == list(range(7))
        alarm.clear()
        arm.reset_error()
        assert arm.is_software_stopped()
        assert not writes


def test_pro_stop_cancels_a_profile_still_preparing_rates():
    with drive_bus("left", [0.0] * 7, acknowledge_targets=True) as (arm, _, _, writes):
        arm.enable(mode=ControlMode.PP)

        def rates():
            yield 0.1
            arm.stop()
            arm.get_angles()  # fence the stop's own hold writes
            writes.clear()
            yield from [0.1] * 6

        with pytest.raises(CANError, match="cancelled before"):
            arm.set_velocities(rates())
        arm.get_angles()
        assert not writes


@pytest.mark.parametrize("side", ["left", "right"])
def test_pro_drive_zero_resets_only_the_session_offsets(side):
    maintenance = [[] for _ in range(7)]
    turns = 0

    def drive(i, op, payload):
        if op in (0xFE, 0x87, 0x0D):
            maintenance[i].append(op)
        if 0x87 in maintenance[i]:
            if op == 0x06:
                return (turns << 24).to_bytes(4, "big", signed=True)
            if op == 0x94:
                return (turns << 16).to_bytes(3, "big", signed=True) + bytes(4)
        return payload

    with drive_bus(side, [0.1] * 7, acknowledge_targets=True, reply=drive) as (
        arm,
        _,
        _,
        writes,
    ):
        arm.set_calibration(motor_zero_turns=[0.0, 0.5, 0, 0, 0, 0, 0])
        arm.disable()
        arm.read_feedback()
        before = arm.get_snapshot()
        assert before.angles[1] != 0.0
        writes.clear()
        arm.calibrate_zero()
        assert not writes  # no multi-byte commands or implicit motion
        assert maintenance == [[0xFE, 0x87, 0x0D]] * 7
        after = arm.get_snapshot()
        assert after.angles == pytest.approx([0.0] * 7)
        assert after.captured_at > before.captured_at
        turns = 1
        assert arm.get_angles() == pytest.approx(
            [math.tau / r for r in (100, 100, -100, 100, 100, 100, 100)]
        )


@pytest.mark.parametrize("stale", [0x06, 0x94])
def test_pro_drive_zero_rejects_cancellation_and_does_not_retry_failed_readback(stale):
    persistent = []

    def unresponsive_drive(i, op, payload):
        if op in (0x87, 0x0D):
            persistent.append((i, op))
        if persistent and op != stale and op in (0x06, 0x94):
            return bytes(len(payload))
        return payload

    with drive_bus(
        "right", [0.0] * 6 + [0.1], acknowledge_targets=True, reply=unresponsive_drive
    ) as (arm, _, _, _):
        arm.disable()
        cancel = threading.Event()
        cancel.set()
        with pytest.raises(StateError, match="cancelled"):
            arm.calibrate_zero(cancel_event=cancel)
        assert not persistent
        with pytest.raises(CANError, match="unconfirmed.*J7"):
            arm.calibrate_zero()
        assert persistent == [(i, op) for i in range(7) for op in (0x87, 0x0D)]


def test_pro_stop_timeout_stays_visible_until_confirmed_disable():
    with drive_bus("left", [0.0] * 7, acknowledge_targets=True) as (arm, _, _, _):
        arm.enable()
        with pytest.raises(TimeoutError):
            arm.stop(timeout_s=0.1)
        arm.stop()
        for joint in arm.get_enable_state().joints:
            assert joint.enabled and not joint.motion_ready
            assert joint.motion_blocked_by == "stop_unconfirmed"
        with pytest.raises(CANError, match=r"disable\(\)"):
            arm.enable()
        arm.disable()
        assert all(
            j.motion_blocked_by == "disabled" for j in arm.get_enable_state().joints
        )


@pytest.mark.parametrize("failure", ["first_lock", "partial_lock", "disable_readback"])
def test_pro_close_keeps_unconfirmed_shutdown_for_retry(monkeypatch, failure):
    from linkerbot_transport.native import _VirtualDriver

    write = _VirtualDriver.write

    def inject(driver, motor, extended, data):
        if data == b"\xf4\x00" and motor == {"first_lock": 51, "partial_lock": 54}.get(
            failure
        ):
            raise OSError("injected lock failure")
        if data == b"\x2a\x00" and failure == "disable_readback":
            return  # Backend accepts the write but the drive ignores it.
        return write(driver, motor, extended, data)

    with drive_bus("right", [0.0] * 7, acknowledge_targets=True) as (arm, _, _, writes):
        arm.enable()
        writes.clear()
        with monkeypatch.context() as patch:
            patch.setattr(_VirtualDriver, "write", inject)
            with pytest.raises(CANError):
                arm.close()
        assert not arm.get_snapshot().connected
        with pytest.raises(StateError):
            arm.enable()
        assert not any(data == b"\x2a\x00" for _, data in writes)
        arm.close()
        assert [payload for _, payload in writes[-14:]] == [b"\xf4\x00"] * 7 + [
            b"\x2a\x00"
        ] * 7
        writes.clear()
        arm.close()
        assert not writes


def test_pro_snapshot_wait_does_not_queue_behind_target_admission(monkeypatch):
    pytest.importorskip("pinocchio")
    start = [0.0] * 7
    entered, release = threading.Event(), threading.Event()
    with (
        drive_bus("left", start, acknowledge_targets=True) as (arm, _, _, _),
        ThreadPoolExecutor(2) as pool,
    ):
        arm.enable()
        arm.read_feedback()
        before = arm.get_snapshot()
        invoke = arm._invoke

        def blocked(callback, *args):
            if callback.__name__ == "set_targets":
                entered.set()
                assert release.wait(2)
            return invoke(callback, *args)

        monkeypatch.setattr(arm, "_invoke", blocked)
        setting = pool.submit(arm.set_angles, start)
        try:
            assert entered.wait(1)
            sample = pool.submit(arm.wait_for_snapshot, before, 0.005).result(
                timeout=0.4
            )
            assert sample is before and not setting.done()
        finally:
            release.set()
        setting.result(timeout=1)


def test_pro_disable_preempts_enable_before_release():
    with (
        drive_bus("left", [0.0] * 7, acknowledge_targets=True) as (arm, _, _, writes),
        ThreadPoolExecutor(1) as calls,
    ):
        enabling = calls.submit(arm.enable)
        # Interrupt the first brake settling period, not an already enabled arm.
        until = time.monotonic() + 1
        while not writes and time.monotonic() < until:
            time.sleep(0.001)
        assert writes[0] == (0, b"\xf4\x00")
        arm.disable()
        with pytest.raises(CANError):
            enabling.result(timeout=2)
        assert all(data not in (b"\x2a\x01", b"\xf4\x01") for _, data in writes)
        assert arm.get_enable_state().state == "disabled"


@pytest.mark.parametrize(
    ("cancel", "error"), [("stop", CANError), ("close", StateError)]
)
@pytest.mark.parametrize("mode", [ControlMode.CSP, ControlMode.PP])
def test_pro_stop_invalidates_already_admitted_enable(monkeypatch, cancel, error, mode):
    with (
        drive_bus("left", [0.0] * 7, acknowledge_targets=True) as (arm, _, _, writes),
        ThreadPoolExecutor(1) as calls,
    ):
        entered, proceed = threading.Event(), threading.Event()
        invoke = arm._invoke

        def delay(callback, *args):
            if callback.__name__ in ("enable", "enable_pp"):
                entered.set()
                assert proceed.wait(2)
            return invoke(callback, *args)

        monkeypatch.setattr(arm, "_invoke", delay)
        enable = calls.submit(arm.enable, mode=mode)
        assert entered.wait(1)
        getattr(arm, cancel)()
        proceed.set()
        with pytest.raises(error):
            enable.result(timeout=2)
        assert not writes


def test_pro_polling_during_brake_settling_keeps_receiving():
    with drive_bus("right", [0.0] * 7, acknowledge_targets=True) as (arm, _, _, _):
        # More than one inbox of replies over the two 150 ms transitions.
        arm.start_polling(
            PollingPlan(joint_state_hz=150, current_hz=190, temperature_hz=10)
        )
        arm.enable()
        assert arm.get_enable_state().state == "enabled"
        before = arm.get_snapshot()
        arm.disable()
        assert arm.get_enable_state().state == "disabled"
        assert (
            arm.wait_for_snapshot(before, timeout=1).snapshot_sequence
            > before.snapshot_sequence
        )


def test_pro_brake_release_must_recheck_all_drives():
    def drop_j7(i, op, payload):
        if i == 6 and op == 0x2B and (6, b"\xf4\x01") in writes:
            return b"\x00"
        return payload

    with drive_bus("left", [0.0] * 7, acknowledge_targets=True, reply=drop_j7) as (
        arm,
        _,
        _,
        writes,
    ):
        with pytest.raises(CANError):
            arm.enable()
        assert (6, b"\xf4\x01") in writes
        assert [data for _, data in writes[-14:]] == [b"\xf4\x00"] * 7 + [
            b"\x2a\x00"
        ] * 7
        assert arm.get_enable_state().state == "disabled"


def test_pro_short_disable_and_legacy_brake_cannot_bypass_group_sequence():
    with drive_bus("left", [0.0] * 7, acknowledge_targets=True) as (arm, _, _, writes):
        arm.enable()
        writes.clear()
        with pytest.raises(TimeoutError):
            arm.disable(timeout_s=0.1)
        with pytest.raises(TimeoutError):
            arm.lock_brakes(timeout_s=0.05)
        with pytest.raises(DeviceFaultError):
            arm._reader.write_h75_brake(0, True, 0.5)
        assert arm.get_enable_state().state == "enabled"
        assert not writes
        arm.emergency_stop()
        arm.read_feedback()
        assert [(i, data[0]) for i, data in writes] == [(i, 0x0A) for i in range(7)]


def test_pro_direct_target_rechecks_only_expired_axis_state():
    pytest.importorskip("pinocchio")
    reads = []

    def record(i, op, payload):
        reads.append((i, op))
        return payload

    with drive_bus("left", [0.0] * 7, acknowledge_targets=False, reply=record) as (
        arm,
        fault,
        sent,
        writes,
    ):
        arm.get_joint_limits()
        arm.enable()
        fault.set()
        time.sleep(0.55)
        reads.clear()
        writes.clear()
        with pytest.raises(CANError):
            arm.set_joint_angles({7: 0.01})
        assert reads == [(6, op) for op in (0x2B, 0x55, 0xFF)]
        assert not writes
        reads.clear()
        sent.clear()
        arm.set_joint_angles({1: 0.01})
        assert sent.wait(1)
        assert reads == [(0, op) for op in (0x2B, 0x55, 0xFF)]
        reads.clear()
        sent.clear()
        arm.set_joint_angles({1: 0.02})
        assert sent.wait(1)
        assert not reads


@pytest.mark.parametrize("missing", [0x2B, 0x55, 0xFF])
def test_pro_no_direct_target_if_one_status_register_times_out(missing):
    pytest.importorskip("pinocchio")
    drop = threading.Event()

    def mute(i, op, payload):
        if i == 6 and op == missing and drop.is_set():
            return None
        return payload

    with drive_bus("right", [0.0] * 7, acknowledge_targets=False, reply=mute) as (
        arm,
        _,
        _,
        writes,
    ):
        arm.enable()
        writes.clear()
        time.sleep(0.55)
        drop.set()
        try:
            with pytest.raises(TimeoutError):
                arm.set_joint_angles({7: 0.01})
            assert not arm.get_enable_state(refresh=False).joints[-1].motion_ready
            assert not writes
        finally:
            drop.clear()


def test_pro_target_age_includes_waiting_for_diagnostics():
    pytest.importorskip("pinocchio")
    blocked = threading.Event()

    def mute_voltage(i, op, payload):
        if op == 0x45:
            blocked.set()
            return None
        return payload

    with (
        drive_bus("left", [0.0] * 7, acknowledge_targets=False, reply=mute_voltage) as (
            arm,
            _,
            _,
            writes,
        ),
        ThreadPoolExecutor(1) as calls,
    ):
        arm.get_joint_limits()
        arm.enable()
        arm.set_motion_queue_policy(max_target_age_s=0.02)
        writes.clear()
        diagnostic = calls.submit(arm.get_diagnostics, 0.25)
        assert blocked.wait(1)
        with pytest.raises(TimeoutError):
            arm.set_angles([0.0] * 7)
        with pytest.raises(TimeoutError):
            diagnostic.result(timeout=1)
        assert not writes and arm.get_motion_health().queue.accepted == 0


@pytest.mark.parametrize("side", ["left", "right"])
def test_pro_movej_respects_urdf_velocity_for_both_gear_signs(side):
    pytest.importorskip("pinocchio")
    with drive_bus(side, [0.0] * 7, acknowledge_targets=False) as (arm, _, _, writes):
        arm.enable()
        writes.clear()
        goal = [0.0, 0.0, 1.2, -1.2 if side == "left" else 1.2, 0.0, 0.0, 0.0]
        arm.move_j(goal, max_velocity=1.83, acceleration=6.0)
        arm.read_feedback()
        for joint in (2, 3):
            turns = [
                int.from_bytes(data[1:], "big", signed=True) / (1 << 24)
                for i, data in writes
                if i == joint and data[0] == 0x0A
            ]
            assert abs(turns[-1]) * math.tau / 100 == pytest.approx(1.2, abs=1e-7)
            peak = max(abs(b - a) for a, b in zip([0, *turns], turns))
            assert peak * math.tau / 100 / 0.025 <= 1.83001


def test_pro_fault_blocks_direct_targets_and_native_resume():
    pytest.importorskip("pinocchio")
    with drive_bus("left", [0.0] * 7, acknowledge_targets=True) as (
        arm,
        fault,
        _,
        writes,
    ):
        arm.enable()
        fault.set()
        assert arm.get_enable_state().joints[-1].motion_blocked_by == "faulted"
        with pytest.raises(CANError):
            arm.set_joint_angles({7: 0.01})
        assert arm.get_motion_health().queue.accepted == 0
        fault.clear()
        assert arm.get_enable_state().joints[-1].motion_ready
        arm.emergency_stop()
        assert arm._reader.is_software_stopped()
        arm.read_feedback()
        count = len(writes)
        fault.set()
        with pytest.raises(StateError, match="alarm"):
            arm.resume()
        assert arm.is_software_stopped()
        fault.clear()
        arm.read_feedback()
        arm._reader.resume(1.0)
        assert not arm.is_software_stopped()
        assert len(writes) == count


@pytest.mark.parametrize("axis", range(7))
@pytest.mark.parametrize("bad_reply", [0x2B, 0x55])
def test_pro_emergency_stop_rejects_partial_hold(axis, bad_reply):
    inject = threading.Event()

    def reply(i, op, payload):
        if inject.is_set() and i == axis and op == bad_reply:
            return b"\x00" if op == 0x2B else b"\x01"
        return payload

    with drive_bus("left", [0.0] * 7, acknowledge_targets=True, reply=reply) as (
        arm,
        _,
        _,
        writes,
    ):
        arm.enable()
        inject.set()
        writes.clear()
        with pytest.raises(CANError, match=f"CAN ID {61 + axis}"):
            arm.emergency_stop()
        inject.clear()
        assert arm.is_software_stopped()
        assert writes == [(i, b"\xf4\x00") for i in range(7)]


def test_pro_stop_keeps_axis_fault_when_brake_fallback_fails(monkeypatch):
    from linkerbot_transport.native import _VirtualDriver

    write = _VirtualDriver.write

    def fail_lock(driver, motor, extended, data):
        if data == b"\xf4\x00" and motor == 54:
            raise OSError("injected lock failure")
        return write(driver, motor, extended, data)

    with drive_bus("right", [0.0] * 7, acknowledge_targets=True) as (
        arm,
        alarm,
        _,
        writes,
    ):
        arm.enable()
        alarm.set()
        writes.clear()
        with monkeypatch.context() as patch:
            patch.setattr(_VirtualDriver, "write", fail_lock)
            with pytest.raises(
                CANError, match="alarm on CAN ID 57; .*brake lock failed"
            ):
                arm.emergency_stop()
        assert arm.is_software_stopped()
        alarm.clear()
        arm.emergency_stop()
        assert not any(frame[0] == 0x0A for _, frame in writes)
        assert writes[-7:] == [(i, b"\xf4\x00") for i in range(7)]


@pytest.mark.parametrize("linear", [True, False])
@pytest.mark.parametrize("latch", [True, False])
def test_pro_stop_cancels_calls_preparing_inputs(monkeypatch, linear, latch):
    pytest.importorskip("pinocchio")
    entered, proceed = threading.Event(), threading.Event()

    def pause():
        entered.set()
        assert proceed.wait(3)

    class DelayedTarget(UserDict):
        def __getitem__(self, key):
            pause()
            return super().__getitem__(key)

    start = [0.2, 0.3, 0.2, -0.3, 0.2, -0.2, 0.15]
    with (
        drive_bus("left", start, acknowledge_targets=True) as (arm, _, sent, writes),
        ThreadPoolExecutor(1) as calls,
    ):
        arm.enable()
        if linear:
            goal = arm.forward_kinematics(start[:-1] + [0.16])
            get_model = arm.get_kinematics

            def delayed_model():
                pause()
                return get_model()

            monkeypatch.setattr(arm, "get_kinematics", delayed_model)
            old = calls.submit(arm.move_l, goal)
        else:
            old = calls.submit(arm.set_joint_angles, DelayedTarget({7: 0.16}))
        try:
            assert entered.wait(1)
            if latch:
                arm.emergency_stop()
                arm.read_feedback()
                arm.resume()
            else:
                arm.stop()
            arm.get_angles()  # Fence the stop's own measured-position hold.
            writes.clear()
            sent.clear()
        finally:
            proceed.set()
        with pytest.raises(CANError, match="cancelled before"):
            old.result(timeout=2)
        assert arm.get_angles() == pytest.approx(start, abs=1e-7)
        assert not writes
        arm.set_joint_angles({7: 0.16})
        assert sent.wait(1)
        assert arm.get_angles()[6] == pytest.approx(0.16, abs=1e-7)


def test_pro_movej_reserves_the_latest_joint_limits(monkeypatch):
    pytest.importorskip("pinocchio")
    with (
        drive_bus("left", [0.0] * 7, acknowledge_targets=True) as (arm, _, _, writes),
        ThreadPoolExecutor(1) as calls,
    ):
        arm.enable()
        writes.clear()
        ready, proceed = threading.Event(), threading.Event()
        run = arm._motion_timer._run_stream

        def delay(*args, **kwargs):
            ready.set()
            assert proceed.wait(2)
            return run(*args, **kwargs)

        monkeypatch.setattr(arm._motion_timer, "_run_stream", delay)
        move = calls.submit(arm.move_j, [0.05] + [0.0] * 6, blocking=False)
        assert ready.wait(2)
        limits = arm.get_joint_limits()
        limits[0] = (-1.0, 0.02)
        arm.set_joint_limits(limits)
        proceed.set()
        with pytest.raises(ValidationError):
            move.result(timeout=2)
        assert not writes and not arm.is_moving()


def test_pro_movel_first_target_is_limited_from_measured_start():
    pytest.importorskip("pinocchio")
    start = [0.2, 0.3, 0.2, -0.3, 0.2, -0.2, 0.15]
    with drive_bus("left", start, acknowledge_targets=True) as (arm, _, _, writes):
        arm.enable()
        stale = start.copy()
        stale[0] += 0.04  # Within one motor turn, outside the CSP start tolerance.
        goal = start.copy()
        goal[4] += 0.008
        pose = arm.forward_kinematics(goal)
        stale_pose = arm.forward_kinematics(stale)
        writes.clear()
        arm.move_l(
            pose,
            current_angles=stale,
            current_pose=stale_pose,
            joint_max_velocity=0.1,
        )
        first = next(data for i, data in writes if i == 0 and data[0] == 0x0A)
        turns = int.from_bytes(first[1:], "big", signed=True) / (1 << 24)
        assert abs(turns * math.tau / 100 - start[0]) <= 0.1 / 40 + 1e-7


def test_pro_final_target_rejected_while_diagnostics_owns_reader(monkeypatch):
    pytest.importorskip("pinocchio")
    from concurrent.futures import Future

    from linkerbot_transport.native import _VirtualDriver

    channel = f"pro-final-{uuid4()}"
    start = [0.2, 0.3, 0.2, -0.3, 0.2, -0.2, 0.15]
    depth = Future()
    blocked, release, restored = threading.Event(), threading.Event(), threading.Event()
    write, read = _VirtualDriver.write, _VirtualDriver.read

    def diagnose():
        depth.set_result(arm.get_motion_health().queue.pending_fifo)
        return arm.get_diagnostics()

    def delay(driver, motor, extended, data):
        if motor == 67 and data[0] == 0x0A and not blocked.is_set():
            # Hold the first waypoint until diagnostics has queued its seven
            # reads, even if starting the worker takes longer than a tick.
            expected = depth.result(timeout=1) + 7
            while arm.get_motion_health().queue.pending_fifo < expected:
                assert time.monotonic() < deadline
                time.sleep(0.001)
        if motor == 61 and data == b"\x2b" and depth.done():
            blocked.set()
            assert release.wait(2)
        return write(driver, motor, extended, data)

    def trace(driver):
        reply = read(driver)
        if (
            blocked.is_set()
            and reply
            and reply[0][0] == 67
            and reply[0][2] == b"\x55\x03"
        ):
            restored.set()
        return reply

    with (
        drive_bus("left", start, acknowledge_targets=True, channel=channel) as (
            arm,
            _,
            sent,
            writes,
        ),
        can.Bus(channel=channel, interface="virtual") as peer,
        ThreadPoolExecutor(1) as calls,
    ):
        arm.enable()
        arm.get_joint_limits()
        sent.clear()
        writes.clear()
        monkeypatch.setattr(_VirtualDriver, "write", delay)
        monkeypatch.setattr(_VirtualDriver, "read", trace)
        accepted = arm.get_motion_health().queue.accepted
        arm.move_j(start[:-1] + [0.1504], blocking=False, max_velocity=0.1)
        assert sent.wait(2)
        deadline = time.monotonic() + 1
        diagnosis = calls.submit(diagnose)
        try:
            assert blocked.wait(1)
            # The final waypoint must be pending behind the diagnostic batch.
            while arm.get_motion_health().queue.accepted < accepted + 2:
                assert time.monotonic() < deadline
                time.sleep(0.001)
            for mode in (6, 3):
                peer.send(
                    can.Message(
                        arbitration_id=67, is_extended_id=False, data=[0x55, mode]
                    )
                )
            assert restored.wait(1)
            with pytest.raises(CANError, match="interrupted by stop"):
                diagnosis.result(timeout=max(0, deadline - time.monotonic()))
        finally:
            release.set()
        with pytest.raises(CANError, match="axis 67"):
            arm.wait_motion_done()
        assert diagnosis.done()
        assert sum(data[0] == 0x0A for _, data in writes) == 7
        assert [frame for _, frame in writes[-7:]] == [b"\xf4\x00"] * 7


@pytest.mark.parametrize(("linear", "mode"), [(False, 1), (True, 6)])
def test_pro_stops_on_j7_mode_change_during_trajectory(linear, mode):
    pytest.importorskip("pinocchio")
    start = [0.2, 0.3, 0.2, -0.3, 0.2, -0.2, 0.15]
    goal = start.copy()
    goal[4] += 0.03
    channel = f"pro-mode-{uuid4()}"
    with (
        drive_bus("left", start, acknowledge_targets=True, channel=channel) as (
            arm,
            _,
            sent,
            writes,
        ),
        can.Bus(channel=channel, interface="virtual") as peer,
        ThreadPoolExecutor(1) as calls,
    ):
        arm.enable()
        target_pose = arm.forward_kinematics(goal)
        sent.clear()
        if linear:
            motion = calls.submit(arm.move_l, target_pose, max_angular_velocity=0.03)
        else:
            motion = calls.submit(arm.move_j, goal, max_velocity=0.03)
        assert sent.wait(2)
        peer.send(
            can.Message(
                arbitration_id=67, is_extended_id=False, data=bytes((0x55, mode))
            )
        )
        with pytest.raises(CANError, match="axis 67"):
            motion.result(timeout=2)
        assert not arm.is_moving()
        assert [frame for _, frame in writes[-7:]] == [b"\xf4\x00"] * 7
        assert arm.get_angles()[4] < goal[4]


def test_pro_slow_movel_reports_planning_timeout_without_target_writes():
    pytest.importorskip("pinocchio")
    start = [0.2, 0.3, 0.2, -0.3, 0.2, -0.2, 0.15]
    with drive_bus("left", start, acknowledge_targets=True) as (arm, _, _, writes):
        arm.enable()
        goal = start.copy()
        goal[4] += 0.008
        pose = arm.forward_kinematics(goal)
        writes.clear()
        with pytest.raises(TimeoutError):
            arm.move_l(pose, timeout_s=0.03, max_velocity=2.1e-7)
        assert not writes


@pytest.mark.parametrize("register", [0xFF, 0x55])
def test_pro_watch_stops_when_j7_status_replies_disappear(register):
    pytest.importorskip("pinocchio")
    silent = threading.Event()

    def drop_status(i, op, payload):
        if i == 6 and op == register and silent.is_set():
            return None
        return payload

    with drive_bus("left", [0.0] * 7, acknowledge_targets=True, reply=drop_status) as (
        arm,
        _,
        sent,
        writes,
    ):
        arm.enable()
        sent.clear()
        arm.move_j([0.2] + [0.0] * 6, max_velocity=0.1, blocking=False)
        assert sent.wait(1)
        silent.set()
        with pytest.raises((CANError, TimeoutError)):
            arm.wait_motion_done()
        silent.clear()
        assert [data for _, data in writes[-7:]] == [b"\xf4\x00"] * 7
        assert arm.get_angles()[0] < 0.2


def test_pro_close_preserves_finished_async_failure():
    pytest.importorskip("pinocchio")
    with drive_bus("left", [0.0] * 7, acknowledge_targets=True) as (
        arm,
        fault,
        sent,
        _,
    ):
        arm.enable()
        sent.clear()
        arm.move_j([0.2] + [0.0] * 6, max_velocity=0.1, blocking=False)
        assert sent.wait(1)
        fault.set()
        deadline = time.monotonic() + 2
        while arm.is_moving() and time.monotonic() < deadline:
            time.sleep(0.005)
        assert not arm.is_moving()
        arm.close()
        depths = []
        for _ in range(3):
            with pytest.raises(CANError, match="axis") as exc:
                arm.wait_motion_done()
            depths.append(len(exc.traceback))
        assert len(set(depths)) == 1


def test_dual_pro_movej_movel_and_alarm_stop():
    pytest.importorskip("pinocchio")
    left_start = [0.20, 0.30, 0.20, -0.30, 0.20, -0.20, 0.15]
    right_start = [0.20, -0.30, 0.20, -0.30, 0.20, -0.20, 0.15]
    with (
        drive_bus("left", left_start, acknowledge_targets=True) as (
            left,
            alarm,
            sent,
            left_writes,
        ),
        drive_bus("right", right_start, acknowledge_targets=False) as (
            right,
            _,
            right_sent,
            right_writes,
        ),
        ThreadPoolExecutor(max_workers=2) as calls,
    ):
        for arm, start in ((left, left_start), (right, right_start)):
            assert arm.get_angles() == pytest.approx(start, abs=1e-7)
            arm.set_control_mode("current")
            arm.set_control_mode(ControlMode.PP)
            assert all(
                axis.mode == 6 and not axis.enabled for axis in arm.get_diagnostics()
            )
            arm.start_polling(PollingPlan(joint_state_hz=40))

        left_enable, right_enable = (
            calls.submit(left.enable),
            calls.submit(right.enable),
        )
        left_enable.result(timeout=3)
        right_enable.result(timeout=3)
        goals = []
        for arm, start in ((left, left_start), (right, right_start)):
            goal = start.copy()
            goal[0] += 0.03
            goals.append(goal)
            assert all(
                axis.mode == 3 and axis.enabled for axis in arm.get_diagnostics()
            )

        sent.clear()
        right_sent.clear()
        for arm, goal in ((left, goals[0]), (right, goals[1])):
            arm.move_j(
                goal,
                blocking=False,
                max_velocity=[0.05] * 7,
                acceleration=0.4,
                deceleration=[0.3] * 7,
            )
            assert arm.is_moving()
        assert sent.wait(1) and right_sent.wait(1)
        assert left.is_moving() and right.is_moving()
        with pytest.raises(StateError):
            left.move_j(left_start, blocking=False)
        previous = left.get_snapshot()
        sample = left.wait_for_snapshot(previous, timeout=0.5)
        assert sample.snapshot_sequence > previous.snapshot_sequence
        for arm in (left, right):
            arm.wait_motion_done()
            assert not arm.is_moving()
        assert left.get_angles() == pytest.approx(goals[0], abs=1e-7)
        assert right.get_angles() == pytest.approx(goals[1], abs=1e-7)
        assert left.get_position_replies() == (b"\x0a\x00",) * 7
        assert right.get_position_replies() == (None,) * 7

        poses = []
        for arm, goal in ((left, goals[0]), (right, goals[1])):
            goal[4] += 0.015
            poses.append(arm.get_kinematics().forward_kinematics(goal))
        assert left.get_last_move_l_plan() is None
        left_move = calls.submit(
            left.move_l,
            poses[0],
            current_angles=left.get_angles(),
            current_pose=left.get_pose(),
            max_velocity=0.08,
            acceleration=0.2,
            max_angular_velocity=0.5,
            angular_acceleration=1.0,
            joint_max_velocity=[0.4] * 7,
            joint_acceleration=0.8,
            joint_deceleration=0.7,
        )
        right_move = calls.submit(right.move_l, poses[1])
        left_move.result(timeout=6)
        right_move.result(timeout=6)
        plan = left.get_last_move_l_plan()
        assert plan["waypoints"] > 1 and plan["duration_s"] > 0
        assert plan["requested_velocity"] == pytest.approx(0.08)
        assert plan["joint_limits_applied"]
        assert max(plan["peak_joint_velocity"]) <= 0.4 + 1e-8
        assert max(plan["peak_joint_acceleration"]) <= 0.8 + 1e-8
        assert max(plan["peak_joint_deceleration"]) <= 0.7 + 1e-8
        for arm, goal in ((left, poses[0]), (right, poses[1])):
            actual = arm.get_pose()
            assert actual.to_list()[:3] == pytest.approx(goal.to_list()[:3], abs=2e-4)
            _, angle = _native.arm_line_extent(actual.to_list(), goal.to_list())
            assert angle < 2e-4

        sent.clear()
        longer = left.get_angles()
        longer[0] += 0.3
        move = calls.submit(left.move_j, longer, timeout_s=4)
        assert sent.wait(timeout=1)
        left.stop()
        with pytest.raises(CANError, match="stopped"):
            move.result(timeout=3)
        assert left.get_angles()[0] < longer[0]
        assert all(axis.enabled for axis in left.get_diagnostics())

        sent.clear()
        left.move_j(longer, blocking=False, timeout_s=4)
        assert sent.wait(timeout=1)
        alarm.set()
        with pytest.raises(CANError, match="axis"):
            left.wait_motion_done()
        assert not left.is_moving()
        count = len(left_writes)
        time.sleep(0.10)
        assert len(left_writes) == count  # Polling continues, but no motion traffic.
        assert [payload for _, payload in left_writes[-7:]] == [b"\xf4\x00"] * 7
        left.disable()
        assert all(not axis.enabled for axis in left.get_diagnostics())

    assert [payload for _, payload in right_writes[-7:]] == [b"\x2a\x00"] * 7


@pytest.mark.parametrize("blocked_frame", [1, 4])
def test_pro_health_counts_the_entire_native_batch(monkeypatch, blocked_frame):
    pytest.importorskip("pinocchio")
    from linkerbot_transport.native import _VirtualDriver

    entered, resume = threading.Event(), threading.Event()
    write = _VirtualDriver.write
    seen = 0

    def gated(driver, index, extended, data):
        nonlocal seen
        if data[:1] == b"\x0a":
            seen += 1
            if seen == blocked_frame:
                entered.set()
                assert resume.wait(2)
        return write(driver, index, extended, data)

    start = [0.0] * 7
    with drive_bus("left", start, acknowledge_targets=True) as (arm, _, _, _):
        arm.enable()
        monkeypatch.setattr(_VirtualDriver, "write", gated)
        try:
            arm.set_angles(start)
            assert entered.wait(1)
            queue = arm.get_motion_health().queue
            assert queue.in_flight and queue.in_flight_frames == 7
        finally:
            resume.set()
        until = time.monotonic() + 1
        while arm.get_motion_health().queue.in_flight and time.monotonic() < until:
            time.sleep(0.002)
        assert arm.get_motion_health().queue.in_flight_frames == 0


def test_pro_direct_targets_and_queue_feedback():
    pytest.importorskip("pinocchio")
    start = [0.2, 0.3, 0.2, -0.3, 0.2, -0.2, 0.15]
    with drive_bus("left", start, acknowledge_targets=True) as (arm, _, sent, writes):
        arm.set_motion_queue_policy(max_target_age_s=0.5)
        assert arm.get_motion_health().last_outcome is None
        arm.enable()
        writes.clear()
        sent.clear()
        arm.set_joint_angles({3: 0.21})
        assert sent.wait(1)
        assert arm.get_angles()[2] == pytest.approx(0.21, abs=1e-7)
        assert [i for i, _ in writes] == [2]
        arm.set_angles(start)
        until = time.monotonic() + 1
        while arm.get_motion_health().last_outcome is None and time.monotonic() < until:
            time.sleep(0.002)
        health = arm.get_motion_health()
        assert health.last_outcome is SendOutcome.DISPATCHED
        assert health.max_target_age_s == 0.5
        assert health.queue.accepted == health.queue.dispatched == 2
        assert health.last_sent_frames == health.last_frame_count == 7
        assert arm.get_angles() == pytest.approx(start, abs=1e-7)
        with pytest.raises(ValidationError):
            arm.set_joint_angles({1: 0.22, 8: 0.0})
        with pytest.raises(ValidationError):
            arm.set_angles([0.0] * 6 + [math.nan])
        assert arm.get_motion_health().queue.accepted == 2
        # Keep echoing targets without a polling worker. This produces more
        # than one full RX inbox of replies.
        for _ in range(42):
            arm.set_angles(start)
            until = time.monotonic() + 1
            while (
                arm.get_motion_health().last_outcome is None
                and time.monotonic() < until
            ):
                time.sleep(0.002)
            assert arm.get_motion_health().last_outcome is SendOutcome.DISPATCHED
        assert arm.get_enable_state().state == "enabled"
        arm.emergency_stop()
        assert arm.is_software_stopped()
        with pytest.raises(StateError):
            arm.set_angles(start)
        arm.read_feedback()
        assert arm.get_enable_state().state == "enabled"
        count = len(writes)
        arm.resume()
        assert not arm.is_software_stopped() and len(writes) == count
        arm.disable()
        assert arm.get_enable_state(refresh=False).state == "disabled"


def test_pro_rejects_invalid_profiles_and_close_cancels_in_flight_move():
    pytest.importorskip("pinocchio")
    start = [0.2, 0.3, 0.2, -0.3, 0.2, -0.2, 0.15]
    goal = [0.5, *start[1:]]
    with drive_bus("left", start, acknowledge_targets=False) as (arm, _, sent, writes):
        arm.enable()
        pose = arm.get_pose()
        before = len(writes)
        with pytest.raises(ValidationError):
            arm.move_j(goal, max_velocity=[0.2] * 6)
        with pytest.raises(ValidationError):
            arm.move_j(goal, max_velocity=[0.1, 0.1, 1.84, 0.1, 0.1, 0.1, 0.1])
        with pytest.raises(ValidationError):
            arm.move_l(pose, joint_max_velocity=[0.1, 0.1, 0.1, 1.84, 0.1, 0.1, 0.1])
        with pytest.raises(ValidationError):
            arm.move_j(goal, deceleration=math.nan)
        with pytest.raises(ValidationError):
            arm.move_l(pose, angular_acceleration=0)
        with pytest.raises(ValueError):
            arm.move_l(pose, current_pose=pose)
        assert len(writes) == before and not arm.is_moving()

        sent.clear()
        arm.move_j(goal, max_velocity=0.1, blocking=False)
        assert sent.wait(1) and arm.is_moving()
        arm.close()
        assert not arm.is_moving()
        arm.wait_motion_done()  # Closing cancelled the worker, not a drive failure.
        with pytest.raises(StateError):
            arm.move_j(goal, blocking=False)

    # Closing must cancel the trajectory, not wait for the requested endpoint.
    final_target = round(goal[0] * 100 / math.tau * (1 << 24))
    assert (0, b"\x0a" + final_target.to_bytes(4, "big", signed=True)) not in writes
    assert [data for _, data in writes[-14:]] == [b"\xf4\x00"] * 7 + [b"\x2a\x00"] * 7
