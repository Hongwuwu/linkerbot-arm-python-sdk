"""Shared CAN runtime, exercised only against python-can virtual buses."""

import sys
import threading
import time
import uuid
from concurrent.futures import ThreadPoolExecutor
from types import SimpleNamespace

import can
import pytest
from can.interfaces.virtual import VirtualBus
from linkerbot_transport import DeviceFaultError, SendOutcome, TransportState

from linkerbot_arm import A7, CANError, StateError, TimeoutError, ValidationError
from linkerbot_arm._transport import arm_dispatcher
from linkerbot_arm._transport.can import ManagedCANDispatcher
from linkerbot_arm._transport.targets import start_feedback_slots
from linkerbot_arm.arm.a7.motor import A7Motor
from linkerbot_arm.arm.h75.motor import H75Motor
from linkerbot_arm.discovery._socketcan import SocketCANProbe
from tests.test_motion_batches import make_arm


@pytest.fixture
def native_channel(monkeypatch):
    monkeypatch.setenv("LINKERBOT_TRANSPORT_BACKEND", "native")
    return f"native-arm-{uuid.uuid4().hex}"


def test_dispatcher_rejects_non_native_backend(monkeypatch):
    monkeypatch.setenv("LINKERBOT_TRANSPORT_BACKEND", "python")
    with pytest.raises(ValidationError, match="Only the native Transport"):
        with arm_dispatcher(SimpleNamespace(), "a7", "left", "test", "virtual"):
            pytest.fail("mixed backend opened")


def test_old_transport_cannot_silently_fall_back(monkeypatch):
    monkeypatch.setenv("LINKERBOT_TRANSPORT_BACKEND", "native")
    monkeypatch.setitem(sys.modules, "linkerbot_transport.native", None)
    with pytest.raises(ValidationError, match="native support"):
        ManagedCANDispatcher("test", "virtual", "p7", "right")


def test_native_discovery_respects_channel_and_rolls_back_failed_open(
    native_channel, monkeypatch
):
    from linkerbot_transport.native import ChannelClaim

    def fail_open(**kwargs):
        raise OSError("test-open-error")

    monkeypatch.setattr("linkerbot_arm.discovery._socketcan.open_bus", fail_open)
    claim = ChannelClaim("socketcan", native_channel, ("native",))
    try:
        with pytest.raises(OSError, match="already open"):
            SocketCANProbe(native_channel)
    finally:
        claim.release()
    with pytest.raises(OSError, match="test-open-error"):
        SocketCANProbe(native_channel)
    ChannelClaim("socketcan", native_channel, ("native",)).release()


def test_native_latest_batch_and_checked_enable(native_channel):
    with (
        VirtualBus(channel=native_channel) as peer,
        ManagedCANDispatcher(native_channel, "virtual", "a7", "right") as dispatcher,
    ):
        assert dispatcher._native
        arm = make_arm(A7, dispatcher)
        for motor in arm._motors:
            motor._enabled = True
        with arm._enable_scope():
            dispatcher._send_checked(
                can.Message(arbitration_id=51, data=b"enable", is_extended_id=False)
            )
        assert bytes(peer.recv(1).data) == b"enable"
        arm.set_angles([0.1] * 7)
        result = dispatcher._last_target_receipt.result(timeout=1)
        assert result.outcome is SendOutcome.DISPATCHED
        assert [peer.recv(1).arbitration_id for _ in range(7)] == list(range(51, 58))
        health = arm.get_motion_health()
        assert health.last_sent_frames == health.last_frame_count == 7
    connection, tx = dispatcher.get_health()
    assert connection.state is TransportState.CLOSED
    assert not tx.running and tx.dispatched == 2
    assert arm.get_motion_health().last_sent_frames == 7


@pytest.mark.parametrize("model,motor_type", [("a7", A7Motor), ("h75", H75Motor)])
def test_native_scalar_state_publishes_via_the_primary_once(
    native_channel, monkeypatch, model, motor_type
):
    with (
        VirtualBus(channel=native_channel) as peer,
        ManagedCANDispatcher(native_channel, "virtual", model, "right") as dispatcher,
        ThreadPoolExecutor(max_workers=1) as pool,
    ):
        motor = motor_type(51, dispatcher)
        raw = []
        forwarded = threading.Event()

        def collect(frame):
            raw.append(bytes(frame.data))
            if bytes(frame.data) == b"\x2b\x00":
                forwarded.set()

        dispatcher.subscribe(collect)

        def forbidden(*args, **kwargs):
            pytest.fail("managed status query used the old Python dispatcher")

        monkeypatch.setattr(dispatcher, "send", forbidden)
        request = pool.submit(motor._query_enable_state, 0.5)
        outgoing = peer.recv(1)
        assert outgoing.arbitration_id == 51 and bytes(outgoing.data) == b"\x2b"
        for mid, data in ((52, b"\x2b\x01"), (51, b"\x55\x05"), (51, b"\x2b\x00")):
            peer.send(can.Message(arbitration_id=mid, is_extended_id=False, data=data))
        sample = request.result(timeout=1)
        assert (
            sample is motor._enable_feedback
            and sample.enabled is False
            and sample.is_fresh()
        )
        assert forwarded.wait(1)
        assert raw.count(b"\x2b\x00") == 1
        if model == "h75":
            assert motor._disabled_revision == 1


def test_native_scalar_state_wait_is_interrupted_by_software_stop(
    native_channel, monkeypatch
):
    with (
        VirtualBus(channel=native_channel) as peer,
        ManagedCANDispatcher(native_channel, "virtual", "a7", "right") as dispatcher,
        ThreadPoolExecutor(max_workers=1) as pool,
    ):
        arm = make_arm(A7, dispatcher)

        def read():
            with arm._enable_scope():
                arm._motors[0]._query_enable_state(2)

        def forbidden(*args, **kwargs):
            pytest.fail("managed enable confirmation used the old Python dispatcher")

        monkeypatch.setattr(dispatcher, "send", forbidden)
        result = pool.submit(read)
        assert bytes(peer.recv(1).data) == b"\x2b"
        started = time.monotonic()
        with arm._software_stop(disable=True):
            pass
        with pytest.raises(StateError, match="Enable interrupted by software stop"):
            result.result(timeout=0.3)
        assert time.monotonic() - started < 0.3
        assert peer.recv(0.025) is None


@pytest.mark.parametrize(
    "model,motor_type,method,opcode,payload,expected,short",
    [
        (
            "a7",
            A7Motor,
            "read_version",
            0x01,
            b"\x01\x21\x56\x01",
            {"firmware_version": "1.33", "hardware_version": "86.1"},
            b"\x01",
        ),
        (
            "h75",
            H75Motor,
            "read_serial_number",
            0x02,
            b"\xa1\xb2\xc3\xd4\xe5\xf6",
            "A1B2C3D4E5F6",
            b"\x01\x02\x03\x04",
        ),
    ],
)
def test_scalar_diagnostics_own_the_register_and_keep_primary_callbacks(
    native_channel,
    monkeypatch,
    model,
    motor_type,
    method,
    opcode,
    payload,
    expected,
    short,
):
    entered = threading.Event()
    primary_release = threading.Event()

    def block_primary(message):
        if bytes(message.data) == bytes([opcode]) + payload:
            entered.set()
            primary_release.wait(2)

    def legacy_send(_message):
        pytest.fail("managed diagnostic fell back to the Python dispatcher")

    with (
        VirtualBus(channel=native_channel) as peer,
        ManagedCANDispatcher(native_channel, "virtual", model, "right") as dispatcher,
        ThreadPoolExecutor(max_workers=2) as workers,
    ):
        dispatcher.subscribe(block_primary)
        read = getattr(motor_type(51, dispatcher), method)
        monkeypatch.setattr(dispatcher, "send", legacy_send)

        def reply(data, ident=51):
            peer.send(
                can.Message(arbitration_id=ident, is_extended_id=False, data=data)
            )

        try:
            first = workers.submit(read)
            assert bytes(peer.recv(1).data) == bytes([opcode])
            # Waiting on this register consumes the timeout without another TX.
            second = workers.submit(read, 0.02)
            with pytest.raises(TimeoutError, match="ownership|read timed out"):
                second.result(1)
            assert peer.recv(0) is None
            reply(bytes([opcode]) + payload, ident=52)
            reply(bytes([opcode ^ 4]) + payload)
            reply(bytes([opcode]) + payload)
            assert entered.wait(1)
            # The native observer can return even if a primary callback blocks.
            assert first.result(1) == expected
        finally:
            primary_release.set()

        truncated = workers.submit(read)
        assert bytes(peer.recv(1).data) == bytes([opcode])
        reply(bytes([opcode]) + short)
        with pytest.raises(StateError, match="too short"):
            truncated.result(1)

        missing = workers.submit(read, 0.05)
        assert bytes(peer.recv(1).data) == bytes([opcode])
        with pytest.raises(TimeoutError, match="matching arm register|read timed out"):
            missing.result(1)


def test_native_target_admission_maps_fault_before_rx_notification(
    native_channel, monkeypatch
):
    def fault(*args, **kwargs):
        raise DeviceFaultError("session fault")

    with ManagedCANDispatcher(native_channel, "virtual", "a7", "right") as dispatcher:
        arm = make_arm(A7, dispatcher)
        for motor in arm._motors:
            motor._enabled = True
        monkeypatch.setattr(dispatcher._tx, "submit", fault)
        with pytest.raises(CANError, match="session fault"):
            arm.set_angles([0.1] * 7)
        with pytest.raises(CANError, match="session fault"):
            arm.set_joint_angles({1: 0.1})
        assert dispatcher._last_target_receipt is None


def test_native_send_fault_reaches_arm_without_extra_traffic(
    native_channel, monkeypatch
):
    notified = threading.Event()
    errors = []

    def report(error):
        errors.append(error)
        notified.set()

    def fail_send(*args, **kwargs):
        raise can.CanError("injected failure")

    monkeypatch.setattr(VirtualBus, "send", fail_send)
    with ManagedCANDispatcher(
        native_channel, "virtual", "a7", "right", on_bus_error=report
    ) as dispatcher:
        for _ in range(dispatcher.MAX_CONSECUTIVE_ERRORS):
            dispatcher.send(can.Message(arbitration_id=51, is_extended_id=False))
        assert notified.wait(1)
        assert len(errors) == 1 and isinstance(errors[0], CANError)


def test_native_lite_masks_motor_id_and_preserves_full_message(native_channel):
    with (
        VirtualBus(channel=native_channel) as peer,
        ManagedCANDispatcher(
            native_channel, "virtual", "a7_lite", "right"
        ) as dispatcher,
    ):
        seen = []
        ready = threading.Event()
        dispatcher.subscribe(lambda message: (seen.append(message), ready.set()))
        for mid in (61, 51):
            peer.send(
                can.Message(arbitration_id=0x110000FD | mid << 8, is_extended_id=True)
            )
        assert ready.wait(1)
        assert [msg.arbitration_id for msg in seen] == [0x110033FD]


@pytest.fixture
def blocked_writer(native_channel, monkeypatch):
    entered, release = threading.Event(), threading.Event()
    send = VirtualBus.send

    def block_first(bus, message, *args, **kwargs):
        if bytes(message.data) == b"block":
            entered.set()
            assert release.wait(3)
        return send(bus, message, *args, **kwargs)

    monkeypatch.setattr(VirtualBus, "send", block_first)
    with (
        VirtualBus(channel=native_channel) as peer,
        ManagedCANDispatcher(native_channel, "virtual", "a7", "right") as dispatcher,
    ):
        try:
            dispatcher.send(
                can.Message(arbitration_id=51, data=b"block", is_extended_id=False)
            )
            assert entered.wait(1)
            yield dispatcher, peer, release
        finally:
            release.set()


def test_native_direct_move_drops_only_unstarted_stream_targets(blocked_writer):
    dispatcher, peer, release = blocked_writer
    arm = make_arm(A7, dispatcher)
    for motor in arm._motors:
        motor._enabled = True
    arm.set_angles([0.1] * 7)
    first = dispatcher._last_target_receipt
    arm.set_angles([0.2] * 7)
    second = dispatcher._last_target_receipt
    targets = tuple(motor._prepare_angle(0.3) for motor in arm._motors)
    direct = dispatcher.send_targets(targets)
    release.set()
    assert first.result(timeout=1).outcome is SendOutcome.SUPERSEDED
    assert second.exception(timeout=1) is not None
    assert direct.result(timeout=1).outcome is SendOutcome.DISPATCHED
    assert bytes(peer.recv(1).data) == b"block"
    assert [peer.recv(1).data for _ in targets] == [t.message.data for t in targets]


@pytest.mark.parametrize("slotted", [False, True])
def test_native_rx_fault_cancels_pending_targets_before_callback(
    blocked_writer, monkeypatch, slotted
):
    dispatcher, peer, release = blocked_writer
    arm = make_arm(A7, dispatcher)
    for motor in arm._motors:
        motor._enabled = True
    slots = start_feedback_slots(dispatcher, 0.005, arm._motors) if slotted else None
    arm.set_angles([0.1] * 7)
    pending = dispatcher._last_target_receipt
    entered, resume = threading.Event(), threading.Event()

    def on_error(error):
        entered.set()
        resume.wait(3)

    monkeypatch.setattr(dispatcher, "_on_bus_error", on_error)
    monkeypatch.setattr(
        dispatcher._route, "get_health", lambda: SimpleNamespace(overflows=1)
    )
    try:
        dispatcher._available.set()
        assert entered.wait(1)
        release.set()
        with pytest.raises(CANError, match="overflowed"):
            pending.result(timeout=1)
        with pytest.raises(StateError if slotted else CANError):
            arm.set_angles([0.2] * 7)
        assert dispatcher._last_target_receipt is pending
        assert bytes(peer.recv(1).data) == b"block"
        assert peer.recv(0.01) is None
    finally:
        resume.set()
        if slots is not None:
            slots.close()


def test_native_stop_discards_pending_enable_preserving_reads(
    blocked_writer, monkeypatch
):
    dispatcher, peer, release = blocked_writer
    arm = make_arm(A7, dispatcher)
    queued = threading.Event()
    submit = dispatcher._submit_target_frames

    def observe(*args, **kwargs):
        receipt = submit(*args, **kwargs)
        queued.set()
        return receipt

    def message(data):
        return can.Message(arbitration_id=51, data=data, is_extended_id=False)

    def enable():
        with arm._enable_scope():
            dispatcher._send_checked(message(b"enable"))

    monkeypatch.setattr(dispatcher, "_submit_target_frames", observe)
    with ThreadPoolExecutor(max_workers=1) as pool:
        try:
            dispatcher.send(message(b"read"))
            enabling = pool.submit(enable)
            assert queued.wait(1)
            with arm._software_stop():
                pass
            with pytest.raises(StateError, match="interrupted"):
                enabling.result(timeout=1)
        finally:
            release.set()
    dispatcher._send_checked(message(b"end"))
    assert [bytes(peer.recv(1).data) for _ in range(3)] == [
        b"block",
        b"read",
        b"end",
    ]


def test_stop_feedback_slots_selectively_cancels_queued_queries(blocked_writer):
    dispatcher, peer, release = blocked_writer
    motor = object()
    slots = start_feedback_slots(dispatcher, 1.0, [motor])
    query = can.Message(arbitration_id=51, data=b"query", is_extended_id=False)
    other = can.Message(arbitration_id=51, data=b"config", is_extended_id=False)

    def read(_notify, deadline):
        return dispatcher._submit_target_frames((query,), deadline_at_s=deadline)

    task = slots.query_task(motor, read)
    receipt = task.begin(None, task.next_due)
    dispatcher.send(other)
    slots.close()
    release.set()
    with pytest.raises(StateError, match="Feedback scheduling stopped"):
        receipt.result(timeout=1)
    assert [bytes(peer.recv(1).data) for _ in range(2)] == [b"block", b"config"]
    assert peer.recv(0.01) is None
