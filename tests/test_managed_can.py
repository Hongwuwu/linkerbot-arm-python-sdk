"""Exercise CANTransport through real transport lifecycle and queues."""

import queue
import struct
import threading
import time
import uuid
from collections import Counter

import can
import pytest
from linkerbot_transport import TransportState, native
from linkerbot_transport.can import CANTransport

from linkerbot_arm._transport import can as managed
from linkerbot_arm.arm.a7.motor import A7Motor, SensorType
from linkerbot_arm.exceptions import CANError, TimeoutError


def wait_until(predicate, timeout=2):
    deadline = time.monotonic() + timeout
    while not predicate():
        assert time.monotonic() < deadline, "condition did not become true"
        time.sleep(0.001)


class VirtualBus:
    """Replace only the I/O layer below the C++ writer and receive router."""

    def __init__(self, *, interface, **kwargs):
        assert interface == "virtual"
        self.incoming = queue.Queue()
        self.sent = []
        self.error = None
        self.stop_error = None

    def recv(self, timeout):
        if self.error is not None:
            raise self.error
        try:
            return self.incoming.get(timeout=timeout)
        except queue.Empty:
            return None

    def emit(self, message):
        self.incoming.put(message)

    def send(self, message, **kwargs):
        self.send_now(message)

    def send_now(self, message):
        self.sent.append(message)

    def disconnect(self, error):
        self.error = error

    def shutdown(self):
        if self.stop_error is not None:
            error, self.stop_error = self.stop_error, None
            raise error


def assert_frames(actual, expected):
    assert len(actual) == len(expected)
    assert all(a.equals(b) for a, b in zip(actual, expected))


@pytest.fixture
def connection(monkeypatch, virtual_drivers, native_cycle_timer):
    adapters = []

    # Exercise each requested backend's model-specific pacing without hardware.
    monkeypatch.setattr(
        managed, "CANTransport", lambda name, backend: CANTransport(name, "virtual")
    )
    monkeypatch.setattr(native, "open_bus", VirtualBus)

    def create(model="a7", side="left", on_error=None, backend_type="virtual"):
        adapter = managed.ManagedCANDispatcher(
            "virtual", backend_type, model, side, on_error
        )
        adapters.append(adapter)
        return adapter, virtual_drivers["virtual"]._bus

    yield create
    for adapter in adapters:
        adapter.stop()
        assert not adapter._recv_thread.is_alive()
        assert not adapter._tx.get_health().running


@pytest.mark.parametrize(
    "model,backend_type,period",
    [
        ("h75", "socketcan", 0.0002),
        ("h75", "virtual", 0.0003),
        ("h75", "pcan", 0.0003),
        ("a7", "socketcan", 0.0001),
    ],
)
def test_model_pacing_preserves_drive_and_backend_budget(
    connection, model, backend_type, period
):
    adapter, backend = connection(model, backend_type=backend_type)
    assert adapter._transport._period == round(period * 1e6)
    # Exercise the configured dispatcher with the complete H75 query sweep.
    messages = [
        can.Message(arbitration_id=mid, data=[cmd], is_extended_id=False)
        for mid in range(61, 68)
        for cmd in (6, 5, 4)
    ]
    for message in messages:
        adapter.send(message)
    wait_until(lambda: len(backend.sent) == len(messages))
    assert_frames(backend.sent, messages)


@pytest.mark.parametrize("model", ["a7", "a7_lite", "p7", "h75"])
@pytest.mark.parametrize("side,mid", [("left", 61), ("right", 51)])
def test_routes_preserve_original_frame_fields(connection, model, side, mid):
    adapter, backend = connection(model, side)
    received = []
    adapter.subscribe(received.append)
    adapter.subscribe(received.append)  # duplicate/fresh bound-method identity
    extended = model == "a7_lite"
    identifier = (0x02FF0000 | mid << 8 | 0xFD) if extended else mid
    message = can.Message(
        arbitration_id=identifier, is_extended_id=extended, data=b"12345678"
    )
    backend.emit(message)
    wait_until(lambda: len(received) == 1)
    assert_frames(received, [message])
    assert adapter.can_interface.interface_name == "virtual"
    if model == "p7":
        flash = can.Message(arbitration_id=0x600 + mid + 6, is_extended_id=False)
        backend.emit(flash)
        wait_until(lambda: len(received) == 2)
        assert received[-1].equals(flash)
    adapter.unsubscribe(received.append)
    # Wait for a second observer so the check cannot race delivery.
    observed = threading.Event()
    adapter.subscribe(lambda _: observed.set())
    backend.emit(message)
    assert observed.wait(1)
    assert len(received) == (2 if model == "p7" else 1)


def test_same_number_with_wrong_frame_format_and_other_motor_do_not_route(connection):
    adapter, backend = connection()
    received = []
    adapter.subscribe(received.append)
    backend.emit(can.Message(arbitration_id=61, is_extended_id=True))
    backend.emit(can.Message(arbitration_id=51, is_extended_id=False))
    wait_until(lambda: adapter.get_health()[0].route_misses == 2)
    assert received == []


@pytest.mark.parametrize("model", ["a7", "a7_lite", "p7", "h75"])
def test_receive_does_not_wait_for_transmit_admission_lock(connection, model):
    adapter, backend = connection(model)
    delivered = threading.Event()
    adapter.subscribe(lambda message: delivered.set())
    extended = model == "a7_lite"
    identifier = (0x020000FD | (61 << 8)) if extended else 61
    message = can.Message(arbitration_id=identifier, is_extended_id=extended)
    with adapter._lock:
        backend.emit(message)
        assert delivered.wait(0.3), "RX waited for unrelated TX admission work"


def test_async_fifo_is_bounded_and_close_does_not_replay_pending_targets(
    connection, monkeypatch
):
    monkeypatch.setattr(managed.ManagedCANDispatcher, "SEND_QUEUE_SIZE", 2)
    adapter, backend = connection()
    entered, release = threading.Event(), threading.Event()
    original = backend.send_now

    def blocked(message):
        entered.set()
        assert release.wait(2)
        original(message)

    backend.send_now = blocked
    messages = [
        can.Message(arbitration_id=61, data=[n], is_extended_id=False) for n in range(4)
    ]
    try:
        assert adapter.send(messages[0]) is None
        assert entered.wait(1)
        assert adapter.send(messages[1]) is None
        assert adapter.send(messages[2]) is None
        with pytest.raises(queue.Full) as error:
            adapter.send(messages[3])
        assert error.value.args == ()
        closer = threading.Thread(target=adapter.stop)
        closer.start()
        assert adapter._stopped.wait(1)
        wait_until(lambda: adapter._tx.get_health().pending_fifo == 0)
        release.set()
        closer.join(2)
        assert not closer.is_alive()
        assert_frames(backend.sent, [messages[0]])
        with pytest.raises(RuntimeError, match="stopped"):
            adapter.send(messages[3])
        assert adapter.get_health()[0].state is TransportState.CLOSED
    finally:
        release.set()


def test_fifo_order_and_native_successful_send_spacing(connection):
    adapter, backend = connection()
    messages = [can.Message(arbitration_id=61, data=[n]) for n in range(12)]
    receipts = [adapter._tx.submit_fifo(m, endpoint_id="arm") for m in messages]
    # Compare C++ claim times. Virtual bus entry is subject to GIL scheduling.
    times = [r.result(timeout=1).claimed_at_s for r in receipts]
    assert_frames(backend.sent, messages)
    intervals = [b - a for a, b in zip(times, times[1:])]
    minimum = adapter.SEND_INTERVAL_S * 0.8
    assert all(interval >= minimum for interval in intervals), intervals


def test_long_physical_send_holds_next_claim(connection):
    adapter, backend = connection()
    entered, release = threading.Event(), threading.Event()
    original = backend.send_now

    def stalled(message):
        if not backend.sent:
            entered.set()
            assert release.wait(2)
        original(message)

    backend.send_now = stalled
    messages = [can.Message(arbitration_id=61, data=[n]) for n in range(2)]
    try:
        first, second = [
            adapter._tx.submit_fifo(m, endpoint_id="arm") for m in messages
        ]
        assert entered.wait(1)
        assert not release.wait(10 * adapter.SEND_INTERVAL_S)
        assert first.claimed_at_s is not None
        assert second.claimed_at_s is None
    finally:
        release.set()
    second.result(timeout=1)
    assert_frames(backend.sent, messages)


def test_configuration_writes_complete_while_all_joints_keep_polling(connection):
    adapter, backend = connection()
    motors = [A7Motor(mid, adapter) for mid in range(61, 68)]
    sensors = (SensorType.POSITION, SensorType.VELOCITY, SensorType.TORQUE)
    observed = threading.Lock()
    polls = Counter()
    writes = []
    measured_velocities = dict.fromkeys(range(61, 68), 0.1)
    original = backend.send_now

    def device_reply(message):
        original(message)
        mid = message.arbitration_id
        data = bytes(message.data)
        with observed:
            if len(data) == 5 and data[0] == 0x1F:
                velocity = struct.unpack("<f", data[1:])[0]
                previous = getattr(motors[mid - 61], "_control_velocity", None)
                writes.append((mid, velocity, previous))
                measured_velocities[mid] = velocity
                return
            if len(data) != 1 or data[0] not in sensors:
                return
            polls[mid, data[0]] += 1
            value = measured_velocities[mid] if data[0] == SensorType.VELOCITY else 0.25
        # Only the remote device is simulated. Replies traverse Transport's
        # receive router, the Arm RX worker, real motor relays and scheduler.
        backend.emit(
            can.Message(
                arbitration_id=mid,
                is_extended_id=False,
                data=data + struct.pack("<f", value),
            )
        )

    backend.send_now = device_reply
    workers = [adapter._recv_thread, adapter._transport._thread]
    try:
        for motor in motors:
            motor.start_polling(dict.fromkeys(sensors, 0.03))
        assert getattr(adapter, "_arm_periodic_scheduler", None) is None
        wait_until(
            lambda: all(
                all(
                    hasattr(motor, field)
                    for field in ("_angle", "_velocity", "_torque")
                )
                for motor in motors
            )
        )
        for round_number in range(3):
            with observed:
                before = polls.copy()
            targets = [0.2 + round_number / 10 + index / 100 for index in range(7)]
            for motor, target in zip(motors, targets):
                # Keep the production checked-send deadline of one second;
                # continuous polling must not starve configuration delivery.
                motor.set_velocity(target)
                assert motor.control_velocity.velocity == target

            def next_poll_round():
                with observed:
                    progressed = all(
                        polls[mid, sensor] > before[mid, sensor]
                        for mid in range(61, 68)
                        for sensor in sensors
                    )
                return progressed and all(
                    motor.velocity.velocity == pytest.approx(target)
                    for motor, target in zip(motors, targets)
                )

            wait_until(next_poll_round)
            with observed:
                delivered = writes[round_number * 7 : (round_number + 1) * 7]
            assert [mid for mid, _, _ in delivered] == list(range(61, 68))
            assert [value for _, value, _ in delivered] == pytest.approx(targets)
            assert all(
                previous is None or previous.velocity != pytest.approx(target)
                for (_, _, previous), target in zip(delivered, targets)
            )
        assert len(writes) == 21
        health = adapter.get_health()[1]
        assert health.expired == health.failed == health.rejected_full == 0
    finally:
        for motor in motors:
            motor.stop_polling()
        adapter.stop()
    assert not adapter._arm_cycle._monitors
    assert adapter._transport._cycle_notify is None
    assert all(not worker.is_alive() for worker in workers)
    assert all(
        not relay._waiters and not relay._request_lock.locked()
        for motor in motors
        for relay in motor._read_relays.values()
    )


def test_rx_disconnect_reports_once_cleans_connection_and_rejects_more_commands(
    connection,
):
    faults = []
    adapter, backend = connection(on_error=faults.append)
    backend.disconnect(OSError("disconnected"))
    wait_until(lambda: not adapter._recv_thread.is_alive())
    assert len(faults) == 1
    assert isinstance(faults[0], CANError)
    assert adapter.get_health()[0].state is TransportState.CLOSED
    assert not adapter.get_health()[1].running
    with pytest.raises(CANError, match="disconnected"):
        adapter.send(can.Message(arbitration_id=61))
    adapter.stop()
    assert len(faults) == 1


def test_background_send_failures_are_observed_and_fault_after_original_threshold(
    connection,
):
    faults = []
    adapter, backend = connection(on_error=faults.append)

    def fail(message):
        raise OSError("write failed")

    backend.send_now = fail
    for _ in range(adapter.MAX_CONSECUTIVE_ERRORS):
        adapter.send(can.Message(arbitration_id=61))
    wait_until(lambda: not adapter._recv_thread.is_alive())
    assert len(faults) == 1
    assert isinstance(faults[0], CANError)
    assert adapter.get_health()[1].failed == adapter.MAX_CONSECUTIVE_ERRORS


def test_receive_overflow_becomes_visible_fault(connection):
    faults = []
    adapter, backend = connection(on_error=faults.append)
    entered, release = threading.Event(), threading.Event()

    def slow_callback(message):
        entered.set()
        assert release.wait(2)

    adapter.subscribe(slow_callback)
    message = can.Message(arbitration_id=61, is_extended_id=False)
    try:
        backend.emit(message)
        assert entered.wait(1)
        for _ in range(257):
            backend.emit(message)
        wait_until(lambda: adapter.get_health()[0].rx_overflows == 1)
        release.set()
        wait_until(lambda: not adapter._recv_thread.is_alive())
        assert "overflow" in str(faults[0])
    finally:
        release.set()


def test_close_failure_retains_transport_for_explicit_retry(connection):
    adapter, backend = connection()
    backend.stop_error = OSError("shutdown failed")
    with pytest.raises(CANError, match="shutdown failed"):
        adapter.stop()
    assert adapter.get_health()[0].state is TransportState.CLOSING
    assert not adapter.get_health()[1].running
    adapter.stop()
    assert adapter.get_health()[0].state is TransportState.CLOSED


def test_concurrent_and_callback_close_finish_without_deadlock(connection):
    adapter, backend = connection()
    entered, release = threading.Event(), threading.Event()

    def callback(message):
        entered.set()
        assert release.wait(2)
        adapter.stop()

    adapter.subscribe(callback)
    backend.emit(can.Message(arbitration_id=61, is_extended_id=False))
    assert entered.wait(1)
    closers = [threading.Thread(target=adapter.stop) for _ in range(2)]
    for closer in closers:
        closer.start()
    release.set()
    for closer in closers:
        closer.join(2)
        assert not closer.is_alive()
    assert not adapter._recv_thread.is_alive()


def test_virtual_can_backend_sends_and_receives_real_transport_frames():
    name = "arm-managed-" + uuid.uuid4().hex
    adapter = managed.ManagedCANDispatcher(name, "virtual", "a7_lite", "left")
    peer = can.Bus(channel=name, interface="virtual")
    seen = threading.Event()
    received = []

    def receive(message):
        received.append(message)
        seen.set()

    adapter.subscribe(receive)
    try:
        command = can.Message(
            arbitration_id=0x0100013D, is_extended_id=True, data=b"12345678"
        )
        adapter.send(command)
        actual = peer.recv(1)
        assert actual.arbitration_id == command.arbitration_id
        assert actual.data == command.data
        feedback = can.Message(
            arbitration_id=0x027F3D00, is_extended_id=True, data=b"87654321"
        )
        peer.send(feedback)
        assert seen.wait(1)
        assert received[0].arbitration_id == feedback.arbitration_id
        assert received[0].data == feedback.data
    finally:
        adapter.stop()
        peer.shutdown()


def test_mapping_keeps_timeout_category():
    from linkerbot_transport.errors import TimeoutError as TransportTimeout

    assert isinstance(managed._mapped_error(TransportTimeout("timeout")), TimeoutError)


@pytest.mark.parametrize("model", ["a7", "a7_lite", "p7", "h75"])
def test_only_addressed_motor_receives_frame_and_observers_keep_order(
    connection, model
):
    from linkerbot_arm.arm.a7_lite.motor import A7liteMotor
    from linkerbot_arm.arm.h75.motor import H75Motor
    from linkerbot_arm.arm.p7.motor_v2 import MotorV2

    adapter, backend = connection(model)
    seen = []
    kind = {
        "a7": A7Motor,
        "a7_lite": A7liteMotor,
        "h75": H75Motor,
        "p7": MotorV2,
    }[model]

    class RecordingMotor(kind):
        def _on_message(self, message):
            seen.append((self._id, message))

    adapter.subscribe(lambda message: seen.append(("before", message)))
    RecordingMotor(66, adapter)
    target = RecordingMotor(67, adapter)
    adapter.subscribe(lambda message: seen.append(("after", message)))
    message = can.Message(
        arbitration_id={
            "a7_lite": 0x02FF43FD,
            "p7": 0x600 + 67,  # V2 parameter responses have another route.
        }.get(model, 67),
        is_extended_id=model == "a7_lite",
    )
    backend.emit(message)
    wait_until(lambda: len(seen) >= 3)
    first = seen[0][1]
    assert first.equals(message)
    expected = [("before", first), (67, first), ("after", first)]
    assert seen == expected
    adapter.unsubscribe(target._on_message)
    backend.emit(message)
    wait_until(lambda: len(seen) >= 5)
    second = seen[3][1]
    assert second.equals(message)
    assert seen == expected + [("before", second), ("after", second)]
