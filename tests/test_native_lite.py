"""A7 Lite device codec and compatibility path on isolated virtual CAN."""

import struct
import threading
import time
import uuid
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from contextlib import nullcontext
from queue import Queue
from unittest.mock import Mock

import can
import pytest
from can.interfaces.virtual import VirtualBus
from linkerbot_transport import _native
from linkerbot_transport._native_tx import monotonic

from linkerbot_arm import (
    A7lite,
    CANError,
    ControlMode,
    PollingPlan,
    StateError,
    TimeoutError,
    ValidationError,
)
from linkerbot_arm._transport.can import ManagedCANDispatcher
from linkerbot_arm.arm.a7_lite.motor import A7liteMotor
from linkerbot_arm.enable_state import _active_enable, _EnableInterrupted
from linkerbot_arm.relay import DataRelay
from tests.test_motion_batches import make_arm


@pytest.fixture
def channel(monkeypatch):
    monkeypatch.setenv("LINKERBOT_TRANSPORT_BACKEND", "native")
    return f"lite-codec-{uuid.uuid4().hex}"


def feedback(mid, *, kind=2, state=2, fault=0, destination=0xFD):
    return can.Message(
        arbitration_id=(kind << 24)
        | (state << 22)
        | (fault << 16)
        | (mid << 8)
        | destination,
        is_extended_id=True,
        data=struct.pack(">HHHH", 32000 + mid, 0, 65535, 300),
    )


@pytest.mark.parametrize("managed", [False, True])
def test_other_master_reports_only_update_measurements(channel, managed):
    with (
        VirtualBus(channel=channel) as peer,
        (
            ManagedCANDispatcher(channel, "virtual", "a7_lite", "right")
            if managed
            else nullcontext(Mock())
        ) as dispatcher,
    ):
        motor = A7liteMotor(51, dispatcher)
        send = peer.send if managed else dispatcher.subscribe.call_args.args[0]
        observed = Queue()

        def observe(motor):
            observed.put((motor.velocity.velocity, motor._enabled, motor._fault_code))

        motor._snapshot_received = observe
        send(feedback(51, state=0, fault=3))
        assert observed.get(timeout=1) == (-20.0, False, 3)
        status = motor._drive_status
        sample = motor._enable_feedback
        type2 = motor._type2_sample
        report = feedback(51, kind=24, destination=0)
        report.data[2:4] = b"\xff\xff"
        send(report)
        assert observed.get(timeout=1) == (20.0, False, 3)
        assert motor._drive_status == status and motor._enable_feedback is sample
        assert motor._type2_sample == type2

        send(feedback(51, kind=24))
        assert observed.get(timeout=1) == (-20.0, True, 0)
        assert motor._type2_sample == type2


@pytest.mark.parametrize("side,first", [("left", 61), ("right", 51)])
def test_public_lite_constructor_uses_native_startup(channel, monkeypatch, side, first):
    pytest.importorskip("pinocchio")
    assert hasattr(_native.ArmDevice, "read_lite_startup")

    def forbidden(*args, **kwargs):
        pytest.fail("The public constructor used a Python startup relay")

    monkeypatch.setattr(A7liteMotor, "read_initial_state", forbidden)
    monkeypatch.setattr(A7liteMotor, "_read_register", forbidden)
    legacy_send = VirtualBus.send
    addresses = _native.arm_protocol.lite
    params = {
        "position": 0.125,
        "profile_velocity": 1.0,
        "profile_acceleration": 2.0,
        "position_kp": 3.0,
        "velocity_kp": 4.0,
        "velocity_ki": 5.0,
        "velocity_filter": 0.5,
        "velocity_limit": 6.0,
    }
    values = {addresses[name]: value for name, value in params.items()}
    counts = Counter()

    with VirtualBus(channel=channel) as peer:

        def respond(bus, frame, *args, **kwargs):
            result = legacy_send(bus, frame, *args, **kwargs)
            if bus is peer:
                return result
            mid = frame.arbitration_id & 255
            register = struct.unpack("<H", frame.data[:2])[0]
            assert frame.arbitration_id == 0x1100FD00 | mid and frame.is_extended_id
            assert first <= mid < first + 7 and register in values
            counts[mid, register] += 1
            # Test startup's existing 100/200 ms retry and preservation of
            # real feedback received while the native reader owns the inbox.
            if register == addresses["position"] and counts[mid, register] == 1:
                legacy_send(peer, feedback(mid))
                if mid == first + 6:
                    return result
            legacy_send(
                peer,
                can.Message(
                    arbitration_id=0x110000FD | (mid << 8),
                    is_extended_id=True,
                    data=frame.data[:4] + struct.pack("<f", values[register]),
                ),
            )
            return result

        monkeypatch.setattr(VirtualBus, "send", respond)
        started = monotonic()
        with A7lite(side, channel, "virtual") as arm:
            assert arm.get_angles() == [
                (32000 + mid) / 65535 * 25.14 - 12.57 for mid in range(first, first + 7)
            ]
            snapshot = arm.get_snapshot()
            assert snapshot.angles == tuple(arm.get_angles())
            assert started <= snapshot.captured_at <= monotonic()
            assert [motor.control_angle.angle for motor in arm._motors] == [0.125] * 7
            assert all(motor.speed_filt_gain == 0.5 for motor in arm._motors)
        assert not arm._can_dispatcher._recv_thread.is_alive()
    expected = Counter(
        {
            (mid, register): 1 + (register == addresses["position"])
            for mid in range(first, first + 7)
            for register in values
        }
    )
    expected[first + 6, addresses["position"]] += 1
    assert counts == expected


@pytest.mark.parametrize(
    "failure", ["missing_axis", "missing_parameter", "nonfinite_parameter"]
)
def test_public_lite_startup_failure_closes_primary_route(
    channel, monkeypatch, failure
):
    pytest.importorskip("pinocchio")
    addresses = _native.arm_protocol.lite
    legacy_send = VirtualBus.send
    counts = Counter()

    with VirtualBus(channel=channel) as peer:

        def respond(bus, frame, *args, **kwargs):
            result = legacy_send(bus, frame, *args, **kwargs)
            if bus is peer:
                return result
            mid = frame.arbitration_id & 255
            register = struct.unpack("<H", frame.data[:2])[0]
            assert frame.arbitration_id == 0x1100FD00 | mid and frame.is_extended_id
            counts[mid, register] += 1
            if (failure == "missing_axis" and mid == 57) or (
                failure == "missing_parameter"
                and register == addresses["profile_velocity"]
            ):
                return result
            invalid = (
                failure == "nonfinite_parameter"
                and register == addresses["profile_velocity"]
            )
            legacy_send(
                peer,
                can.Message(
                    arbitration_id=0x110000FD | (mid << 8),
                    is_extended_id=True,
                    data=frame.data[:4]
                    + struct.pack("<f", float("nan") if invalid else 0.125),
                ),
            )
            return result

        monkeypatch.setattr(VirtualBus, "send", respond)
        if failure == "missing_axis":
            with pytest.raises(
                StateError, match=r"57.*startup discovery.*6 responded.*57=2"
            ):
                A7lite("right", channel, "virtual")
            assert counts == Counter(
                {(mid, addresses["position"]): 1 + (mid == 57) for mid in range(51, 58)}
            )
        else:
            with pytest.raises(TimeoutError):
                A7lite("right", channel, "virtual")
            assert counts[51, addresses["profile_velocity"]] == 1
            assert counts[51, addresses["position"]] == 2

        # A duplicate primary owner would fail this immediate reopen while the
        # peer still keeps the same virtual channel alive.
        with ManagedCANDispatcher(channel, "virtual", "a7_lite", "right") as dispatcher:
            assert dispatcher._recv_thread.is_alive()
        assert not dispatcher._recv_thread.is_alive()


def test_lite_snapshot_and_checked_position_batch(channel, monkeypatch):
    # The session device owns the cache even without a standalone constructor.
    monkeypatch.delattr(_native, "A7LiteState")
    with (
        VirtualBus(channel=channel) as peer,
        ManagedCANDispatcher(channel, "virtual", "a7_lite", "right") as dispatcher,
    ):
        arm = make_arm(A7lite, dispatcher)
        arm._closed = False
        arm._control_modes = [ControlMode.PP] * 7
        assert arm._native_feedback is dispatcher._device.lite_state
        initial = arm.get_snapshot()
        for mid in range(51, 58):
            peer.send(feedback(mid))
        first = arm.wait_for_snapshot(initial, 1)
        assert first.snapshot_sequence == 1
        assert first.angles == tuple(
            (32000 + mid) / 65535 * 25.14 - 12.57 for mid in range(51, 58)
        )
        assert first.measured_speeds == (
            -20.0,
            -20.0,
            -44.0,
            -50.0,
            -33.0,
            -33.0,
            -33.0,
        )
        assert first.torques == (60.0, 60.0, 17.0, 36.0, 14.0, 14.0, 14.0)
        assert all(m.temperature.temperature == 30 for m in arm._motors)
        assert arm._native_feedback.snapshot()[1] == first.captured_at

        with pytest.raises(ValidationError):
            arm.set_angles([0.0] * 6 + [2.1])
        assert peer.recv(0) is None
        target = [i * 0.125 for i in range(-3, 4)]
        arm.set_angles(target)
        for mid, angle in enumerate(target, 51):
            frame = peer.recv(1)
            assert frame.is_extended_id and frame.arbitration_id == 0x1200FD00 | mid
            assert bytes(frame.data) == struct.pack("<HHf", 0x7016, 0, angle)
        assert [m.control_angle.angle for m in arm._motors] == target

        # A report counts towards a full snapshot but not a repeated Type2 query.
        peer.send(feedback(51, kind=24, destination=0))
        for mid in range(52, 57):
            peer.send(feedback(mid))
        peer.send(feedback(57, fault=3))
        second = arm.wait_for_snapshot(first, 1)
        assert second.snapshot_sequence == 2 and second.captured_at > first.captured_at
        assert arm._motors[0]._type2_sample[0] == 1
        with pytest.raises(StateError, match="fault"):
            arm.set_angles(target)
        assert peer.recv(0) is None
        arm._disconnect_snapshots()
        assert not arm.get_snapshot().connected


def test_lite_native_polling_seeds_snapshot_from_latest_feedback(channel, monkeypatch):
    with (
        VirtualBus(channel=channel) as peer,
        ManagedCANDispatcher(channel, "virtual", "a7_lite", "right") as dispatcher,
    ):
        arm = make_arm(A7lite, dispatcher)
        arm._closed = False
        original = VirtualBus.send
        queries = []
        raw = Queue()
        # The native handshake must leave the primary inbox and raw fan-out
        # active; it cannot take the receiver or use the old Python TX relay.
        dispatcher.subscribe(raw.put_nowait)

        def reply(bus, message, *args, **kwargs):
            result = original(bus, message, *args, **kwargs)
            if bus is not peer and message.arbitration_id >> 24 == 24:
                queries.append((message.arbitration_id, bytes(message.data)))
                original(peer, feedback(message.arbitration_id & 255))
            return result

        monkeypatch.setattr(VirtualBus, "send", reply)
        try:
            arm.start_polling(PollingPlan(joint_state_hz=50))
            assert (
                queries[:14]
                == [
                    (0x1800FD00 | mid, bytes.fromhex("0102030405060000"))
                    for mid in range(51, 58)
                ]
                * 2
            )
            assert raw.get(timeout=1).arbitration_id == feedback(51).arbitration_id
            first = arm.get_snapshot()
            assert first.snapshot_sequence == 1
            assert arm.wait_for_snapshot(first, 1).snapshot_sequence > 1
        finally:
            arm.stop_polling()


def test_lite_native_polling_rejects_type24_instead_of_type2(channel, monkeypatch):
    with (
        VirtualBus(channel=channel) as peer,
        ManagedCANDispatcher(channel, "virtual", "a7_lite", "right") as dispatcher,
    ):
        arm = make_arm(A7lite, dispatcher)
        arm._closed = False
        original = VirtualBus.send
        queries = Counter()

        def reply(bus, message, *args, **kwargs):
            result = original(bus, message, *args, **kwargs)
            if bus is not peer and message.arbitration_id >> 24 == 24:
                mid = message.arbitration_id & 255
                queries[mid] += 1
                report = mid == 54 and queries[mid] == 2
                original(peer, feedback(mid, kind=24 if report else 2))
            return result

        monkeypatch.setattr(VirtualBus, "send", reply)
        with pytest.raises(
            StateError, match="Motor 54 did not acknowledge repeated report-OFF"
        ):
            arm.start_polling(PollingPlan(joint_state_hz=50))
        assert not getattr(arm, "_polling", False)
        assert queries == Counter({mid: 1 + (mid <= 54) for mid in range(51, 58)})
        assert dispatcher._recv_thread.is_alive()


@pytest.mark.parametrize(
    "result", ["unchanged", "changed", "one_enabled", "bad_readback"]
)
def test_managed_lite_configure_modes_uses_checked_native_wire(
    result, channel, monkeypatch
):
    with (
        VirtualBus(channel=channel) as peer,
        ManagedCANDispatcher(channel, "virtual", "a7_lite", "right") as dispatcher,
    ):
        arm = make_arm(A7lite, dispatcher)
        arm._closed = False
        modes = dict.fromkeys(range(51, 58), 1)
        original = VirtualBus.send
        frames = []

        def forbidden(*args, **kwargs):
            pytest.fail("The managed mode transaction used Python motor callbacks")

        monkeypatch.setattr(A7liteMotor, "_read_run_mode", forbidden)
        monkeypatch.setattr(A7liteMotor, "_query_drive_state", forbidden)
        monkeypatch.setattr(A7liteMotor, "set_control_mode", forbidden)

        def respond(bus, frame, *args, **kwargs):
            sent = original(bus, frame, *args, **kwargs)
            if bus is peer:
                return sent
            kind, mid = frame.arbitration_id >> 24, frame.arbitration_id & 255
            frames.append((kind, mid))
            if kind == 17:
                assert bytes(frame.data[:2]) == b"\x05\x70"
                original(
                    peer,
                    can.Message(
                        arbitration_id=0x110000FD | (mid << 8),
                        is_extended_id=True,
                        data=frame.data[:4] + struct.pack("<I", modes[mid]),
                    ),
                )
            elif kind == 24:
                status = feedback(mid)
                if result != "one_enabled" or mid != 53:
                    status.arbitration_id &= ~(2 << 22)
                original(peer, status)
            else:
                assert kind == 18 and bytes(frame.data) == struct.pack(
                    "<HHI", 0x7005, 0, 5
                )
                if result != "bad_readback":
                    modes[mid] = 5
            return sent

        monkeypatch.setattr(VirtualBus, "send", respond)
        desired = [ControlMode.PP] * 7
        if result != "unchanged":
            desired[1] = ControlMode.CSP
        expected = [(17, mid) for mid in range(51, 58)]
        if result != "unchanged":
            expected += [(24, mid) for mid in range(51, 58)]
        if result in ("changed", "bad_readback"):
            expected.extend(((18, 52), (17, 52)))
        if result == "one_enabled":
            with pytest.raises(StateError, match="Disable A7 Lite"):
                arm.set_control_modes(desired)
        elif result == "bad_readback":
            with pytest.raises(StateError, match="Motor 52 did not confirm run_mode"):
                arm.set_control_modes(desired)
        else:
            arm.set_control_modes(desired)
        assert arm.control_modes == (
            desired if result in ("unchanged", "changed") else [ControlMode.PP] * 7
        )
        assert frames == expected


@pytest.mark.parametrize("failed", [(), (52, 55)])
def test_managed_lite_disable_sends_every_axis_without_feedback(
    channel, monkeypatch, failed
):
    with (
        VirtualBus(channel=channel) as peer,
        ManagedCANDispatcher(channel, "virtual", "a7_lite", "right") as dispatcher,
    ):
        arm = make_arm(A7lite, dispatcher)
        for motor in arm._motors:
            motor._enabled = True
            motor._enable_pending = True
        arm._closed = False
        sent = VirtualBus.send
        attempts = []

        def write(bus, frame, *args, **kwargs):
            if bus is not peer:
                mid = frame.arbitration_id & 255
                attempts.append(mid)
                assert frame.arbitration_id == 0x0400FD00 | mid
                assert frame.is_extended_id and bytes(frame.data) == bytes(8)
                if mid in failed:
                    raise can.CanOperationError(f"Type4 failed for {mid}")
            return sent(bus, frame, *args, **kwargs)

        def forbidden(*args, **kwargs):
            pytest.fail("Managed disable used the Python checked-send path")

        monkeypatch.setattr(A7liteMotor, "_send_checked", forbidden)
        monkeypatch.setattr(VirtualBus, "send", write)
        if failed:
            with pytest.raises(CANError, match="Type4 failed for 52"):
                arm.disable()
        else:
            arm.disable()

        assert attempts == list(range(51, 58))
        expected = [mid for mid in attempts if mid not in failed]
        assert [peer.recv(0.2).arbitration_id & 255 for _ in expected] == expected
        assert peer.recv(0.025) is None
        assert [motor._enabled for motor in arm._motors] == [
            mid in failed for mid in attempts
        ]
        assert [motor._enable_pending for motor in arm._motors] == [
            mid in failed for mid in attempts
        ]


def test_native_lite_timed_out_stop_cannot_send_late(channel, monkeypatch):
    entered, release = threading.Event(), threading.Event()
    sent = VirtualBus.send

    def write(bus, frame, *args, **kwargs):
        if bytes(frame.data) == b"held":
            entered.set()
            assert release.wait(2)
        return sent(bus, frame, *args, **kwargs)

    monkeypatch.setattr(VirtualBus, "send", write)
    with (
        VirtualBus(channel=channel) as peer,
        ManagedCANDispatcher(channel, "virtual", "a7_lite", "right") as dispatcher,
    ):
        try:
            dispatcher.send(
                can.Message(arbitration_id=51, is_extended_id=False, data=b"held")
            )
            assert entered.wait(1)
            with pytest.raises(TimeoutError, match="Lifecycle CAN send timed out"):
                dispatcher._write_lifecycle(dispatcher._device.write_lite_stop, 0, 0.02)
        finally:
            release.set()
        dispatcher._write_lite_stop(52)
        assert bytes(peer.recv(0.2).data) == b"held"
        assert peer.recv(0.2).arbitration_id == 0x0400FD34
        assert peer.recv(0.025) is None


@pytest.mark.parametrize("claimed", [False, True])
def test_native_lite_enable_preserves_claim_on_stop(channel, monkeypatch, claimed):
    entered, release = threading.Event(), threading.Event()
    cancelled, queued = threading.Event(), threading.Event()
    physical = VirtualBus.send

    def write(bus, frame, *args, **kwargs):
        if bytes(frame.data) == b"hold" or frame.arbitration_id == 0x0300FD33:
            entered.set()
            assert release.wait(3)
        return physical(bus, frame, *args, **kwargs)

    monkeypatch.setattr(VirtualBus, "send", write)
    with (
        VirtualBus(channel=channel) as peer,
        ManagedCANDispatcher(channel, "virtual", "a7_lite", "right") as dispatcher,
        ThreadPoolExecutor(max_workers=1) as pool,
    ):
        motor = A7liteMotor(51, dispatcher)

        def forbidden(*args, **kwargs):
            pytest.fail("managed Type3 used the Python checked-send path")

        monkeypatch.setattr(motor, "_send_checked", forbidden)
        if not claimed:
            dispatcher.send(
                can.Message(arbitration_id=51, is_extended_id=False, data=b"hold")
            )
            assert entered.wait(1)

        def enable():
            token = _active_enable.set(cancelled)
            try:
                motor.enable()
            finally:
                _active_enable.reset(token)

        original = dispatcher._enable_io_revision

        def revision():
            result = original()
            queued.set()
            return result

        monkeypatch.setattr(dispatcher, "_enable_io_revision", revision)
        future = pool.submit(enable)
        try:
            assert queued.wait(1)
            if claimed:
                assert entered.wait(1)
            cancelled.set()
            dispatcher._cancel_native_enable()
            with pytest.raises(_EnableInterrupted) as caught:
                future.result(0.5)
            assert caught.value.may_have_sent is claimed
            assert motor._enable_pending is claimed
        finally:
            release.set()
        frame = peer.recv(1)
        assert frame is not None
        assert frame.arbitration_id == (0x0300FD33 if claimed else 51)
        assert peer.recv(0.025) is None


def test_native_lite_rollback_sends_all_queries_and_retries_only_missing(
    channel, monkeypatch
):
    with (
        VirtualBus(channel=channel) as peer,
        ManagedCANDispatcher(channel, "virtual", "a7_lite", "right") as dispatcher,
    ):
        arm = make_arm(A7lite, dispatcher)
        arm._closed = False
        arm._enable_rollback_pending = True
        frames, counts = [], Counter()
        physical = VirtualBus.send

        def respond(bus, frame, *args, **kwargs):
            sent = physical(bus, frame, *args, **kwargs)
            if bus is not peer:
                kind, mid = frame.arbitration_id >> 24, frame.arbitration_id & 255
                frames.append((kind, mid))
                if kind == 24:
                    assert bytes(frame.data) == b"\x01\x02\x03\x04\x05\x06\x00\x00"
                    counts[mid] += 1
                    if mid != 51 or counts[mid] == 2:
                        status = feedback(mid)
                        status.arbitration_id &= ~(2 << 22)
                        physical(peer, status)
            return sent

        def forbidden(*args, **kwargs):
            pytest.fail("managed rollback fell back to the Python motor sender")

        monkeypatch.setattr(VirtualBus, "send", respond)
        monkeypatch.setattr(A7liteMotor, "_send_checked", forbidden)
        arm.disable()
        assert frames == [
            *((4, mid) for mid in range(51, 58)),
            *((24, mid) for mid in range(51, 58)),
            (24, 51),
        ]
        assert not arm._enable_rollback_pending


def test_single_motor_and_stop_hold_follow_shifted_route(channel, monkeypatch):
    with ManagedCANDispatcher(channel, "virtual", "a7_lite", "left") as dispatcher:
        # Emulate the route map of the offset +4 layout; no physical I/O.
        monkeypatch.setattr(
            dispatcher, "_axis_indices", {(65 + i) << 8: i for i in range(7)}
        )
        motor = A7liteMotor(65, dispatcher)
        cmd = motor._prepare_mit(0, 20, 5000, 100, 60).message
        assert cmd.arbitration_id == 0x01FFFF41
        assert cmd.data == bytes.fromhex("7fffffffffffffff")
        hold = A7lite.__new__(A7lite)._prepare_mit_hold(motor, 0).message
        assert hold.arbitration_id == 0x017FFF41
        assert hold.data == bytes.fromhex("7fff7fff0106028f")  # J1, not J5
        with pytest.raises(ValidationError, match="velocity"):
            motor._prepare_mit(0, 21, 20, 1)


def test_native_mixed_batch_checks_all_axes_before_submission(channel):
    with (
        VirtualBus(channel=channel) as peer,
        ManagedCANDispatcher(channel, "virtual", "a7_lite", "right") as dispatcher,
    ):
        arm = make_arm(A7lite, dispatcher)
        if not hasattr(arm._native_feedback, "encode_targets"):
            pytest.skip("transport extension lacks mixed seven-axis targets")
        arm._closed = False
        arm._control_modes = [ControlMode.PP, ControlMode.CSP, *([ControlMode.MIT] * 5)]
        for motor in arm._motors:
            motor._enabled = True
        targets = [i * 0.125 for i in range(-3, 4)]
        with pytest.raises(ValidationError, match="Joint 6 MIT kp"):
            arm.stream_joint_targets(targets, kps=[10.0] * 6 + [501.0])
        assert peer.recv(0) is None
        arm.stream_joint_targets(
            targets,
            kps=[10.0] * 7,
            kds=[1.0] * 7,
            velocities=[0.25] * 7,
            torques=[-0.75] * 7,
        )
        for i, (motor, angle) in enumerate(zip(arm._motors, targets)):
            expected = (
                motor._prepare_angle(angle)
                if i < 2
                else motor._prepare_mit(angle, 0.25, 10.0, 1.0, -0.75)
            ).message
            actual = peer.recv(1)
            assert actual.arbitration_id == expected.arbitration_id
            assert actual.data == expected.data
            assert motor.control_angle.angle == angle
            if i >= 2:
                assert (motor.mit_velocity, motor.mit_kp, motor.mit_kd) == (
                    0.25,
                    10.0,
                    1.0,
                )


def test_lite_raw_subscriber_and_register_read_share_one_route(channel, monkeypatch):
    with (
        VirtualBus(channel=channel) as peer,
        ManagedCANDispatcher(channel, "virtual", "a7_lite", "right") as dispatcher,
        ThreadPoolExecutor(max_workers=1) as pool,
    ):
        arm = make_arm(A7lite, dispatcher)
        motor = arm._motors[0]
        assert hasattr(dispatcher._device, "read_lite_register")

        def forbidden(*args, **kwargs):
            pytest.fail("The managed register read used a Python reply waiter")

        monkeypatch.setattr(DataRelay, "request", forbidden)

        def read_mode():
            def read():
                token = _active_enable.set(threading.Event())
                try:
                    return motor._read_register(0x7005, timeout_s=1)
                finally:
                    _active_enable.reset(token)

            future = pool.submit(read)
            request = peer.recv(1)
            assert request.arbitration_id == 0x1100FD33
            assert bytes(request.data[:2]) == b"\x05\x70"
            peer.send(
                can.Message(
                    arbitration_id=0x110033FD,
                    is_extended_id=True,
                    data=struct.pack("<HHI", 0x7016, 0, 99),
                )
            )
            peer.send(
                can.Message(
                    arbitration_id=0x110033FD,
                    is_extended_id=True,
                    data=struct.pack("<HHI", 0x7005, 0, 1),
                )
            )
            assert future.result(2) == bytes((1, 0, 0, 0))

        def expect_type2(count):
            # The observer can complete before the primary reader processes
            # the Type2 messages, so check that reader independently.
            deadline = time.monotonic() + 1
            while motor._type2_sample[0] < count and time.monotonic() < deadline:
                time.sleep(0.001)
            assert motor._type2_sample[0] == count

        assert dispatcher._feedback_handlers is not None
        peer.send(feedback(51, destination=0))  # Wrong master.
        read_mode()
        # The register observer can finish ahead of the primary reader.
        # A trailing Type 2 fences both replies before changing subscribers.
        peer.send(feedback(51))
        expect_type2(1)

        raw = Queue()
        dispatcher.subscribe(raw.put_nowait)
        assert dispatcher._feedback_handlers is None
        frame = feedback(51)
        peer.send(frame)
        read_mode()
        observed = raw.get(timeout=1)
        assert (
            observed.arbitration_id == frame.arbitration_id
            and observed.data == frame.data
        )
        assert bytes(raw.get(timeout=1).data[:2]) == b"\x16\x70"
        assert bytes(raw.get(timeout=1).data[:2]) == b"\x05\x70"
        expect_type2(2)

        dispatcher.unsubscribe(raw.put_nowait)
        assert dispatcher._feedback_handlers is not None
        read_mode()
        peer.send(feedback(51))
        expect_type2(3)
        assert raw.empty()
