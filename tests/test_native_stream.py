"""Owned trajectories on the built-in DeviceSession, with no physical CAN."""

import struct
import sys
import threading
import time
import uuid
from concurrent.futures import Future, ThreadPoolExecutor
from contextlib import contextmanager

import can
import pytest
from can.interfaces.virtual import VirtualBus
from linkerbot_transport import SendOutcome, SendResult
from linkerbot_transport._native_tx import monotonic

from linkerbot_arm import (
    A7,
    P7,
    A7lite,
    CANError,
    ControlMode,
    PollingPlan,
    StateError,
    ValidationError,
)
from linkerbot_arm._transport.can import ManagedCANDispatcher
from linkerbot_arm._transport.feedback_slots import _PositionReceipt
from linkerbot_arm._transport.targets import start_feedback_slots
from linkerbot_arm.arm.common import _stream
from linkerbot_arm.arm.common._joint_trajectory import plan_synchronized_joints
from linkerbot_arm.arm.common._stream import stream_positions
from tests.test_motion_batches import make_arm

pytestmark = pytest.mark.usefixtures("native_cycle_timer")


@contextmanager
def stream_arm(model=A7):
    name = f"native-stream-{uuid.uuid4().hex}"
    model_key = "a7_lite" if model is A7lite else model.__name__.lower()
    with (
        VirtualBus(channel=name) as peer,
        ManagedCANDispatcher(name, "virtual", model_key, "right") as dispatcher,
    ):
        arm = make_arm(model, dispatcher)
        if model is A7lite:
            arm._control_modes = [ControlMode.PP] * 7
        for motor in arm._motors:
            motor._enabled = True
        yield arm, peer


def stream(arm, values, **options):
    with arm._motion_timer._stream_scope() as active:
        assert active
        stream_positions(arm, values, **options)


@pytest.mark.parametrize("model", [A7, P7])
def test_owned_stream_admits_all_waypoints_without_python_ticks(model):
    with stream_arm(model) as (arm, peer):
        arm._set_angles = lambda *a, **kw: pytest.fail("unexpected Python target tick")
        started = time.time()
        stream(arm, [[x] * 7 for x in (0.001, 0.002, 0.003)], settle=False)
        receipt = arm._can_dispatcher._last_target_receipt
        assert receipt.result(timeout=1).outcome is SendOutcome.DISPATCHED
        assert receipt.sent_frames == 21
        assert [peer.recv(1).arbitration_id for _ in range(21)] == list(
            range(51, 58)
        ) * 3
        assert all(m._control_angle.angle == 0.003 for m in arm._motors)
        assert all(m._control_angle.timestamp >= started + 0.025 for m in arm._motors)


@pytest.mark.parametrize("model", [A7, A7lite, P7])
def test_native_pp_profile_raises_and_restores_the_same_settings_after_failure(
    model, monkeypatch
):
    with stream_arm(model) as (arm, peer):

        def fallback(*args, **kwargs):
            pytest.fail("the built-in motion used a Python profile write")

        original = CANError("target send failed")

        def fail_after_configuration(*args, **kwargs):
            assert arm.get_control_velocities() == [9.0] * 7
            assert arm.get_control_acceleration() == [8.0] * 7
            raise original

        monkeypatch.setattr(arm._can_dispatcher, "_send_checked", fallback)
        monkeypatch.setattr(_stream, "stream_positions", fail_after_configuration)
        with pytest.raises(CANError) as caught, arm._motion_timer._stream_scope():
            _stream.stream_targets(
                arm, [[0.01] * 7], max_velocity=9.0, max_acceleration=8.0
            )
        assert caught.value is original
        assert arm.get_control_velocities() == [0.5] * 7
        assert arm.get_control_acceleration() == [1.0] * 7

        for velocity, acceleration in ((9.0, 8.0), (0.5, 1.0)):
            wire_joints = arm._motors[:5] if model is P7 else arm._motors
            for field, value in (
                ("velocity", velocity),
                ("acceleration", acceleration),
            ):
                for motor in wire_joints:
                    if model is A7lite:
                        frame = peer.recv(1)
                        assert frame is not None and frame.is_extended_id
                        assert (
                            frame.arbitration_id == (18 << 24) | (0xFD << 8) | motor._id
                        )
                        register = 0x7024 if field == "velocity" else 0x7025
                        assert bytes(frame.data) == struct.pack(
                            "<Hxxf", register, value
                        )
                    else:
                        for opcode in (0x1F,) if field == "velocity" else (0x20, 0x21):
                            frame = peer.recv(1)
                            assert frame is not None and not frame.is_extended_id
                            assert frame.arbitration_id == motor._id
                            assert bytes(frame.data) == struct.pack(
                                "<Bf", opcode, value
                            )
        assert peer.recv(0.02) is None


def test_native_profile_partial_acceleration_restores_all_axes(monkeypatch):
    with stream_arm() as (arm, peer):
        original = KeyboardInterrupt("interrupted after the second profile write")
        native_write = _stream.native.write_motion_profile

        def interrupt_after_second_write(device, values, velocity, accepted):
            if velocity or values[0] != 8.0:
                return native_write(device, values, velocity, accepted)

            def publish(axis):
                accepted(axis)
                if axis == 1:
                    assert arm.get_control_acceleration() == [8.0, 8.0] + [1.0] * 5
                    raise original

            return native_write(device, values, velocity, publish)

        monkeypatch.setattr(
            _stream.native, "write_motion_profile", interrupt_after_second_write
        )
        with (
            pytest.raises(KeyboardInterrupt) as caught,
            arm._motion_timer._stream_scope(),
        ):
            _stream.stream_targets(
                arm, [[0.01] * 7], max_velocity=9.0, max_acceleration=8.0
            )
        assert caught.value is original
        assert arm.get_control_velocities() == [0.5] * 7
        assert arm.get_control_acceleration() == [1.0] * 7

        ids = list(range(51, 58))
        expected = [(mid, 0x1F, 9.0) for mid in ids]
        expected += [(51, 0x20, 8.0), (51, 0x21, 8.0), (52, 0x20, 8.0)]
        expected += [(mid, 0x1F, 0.5) for mid in ids]
        expected += [(mid, opcode, 1.0) for mid in ids for opcode in (0x20, 0x21)]
        for mid, opcode, value in expected:
            frame = peer.recv(1)
            assert frame is not None
            assert (frame.arbitration_id, bytes(frame.data)) == (
                mid,
                struct.pack("<Bf", opcode, value),
            )
        assert peer.recv(0.02) is None


def test_receipt_wakes_on_cancel_and_ignores_late_completion():
    from linkerbot_arm.motion_timer import MotionTimer

    attached = threading.Event()

    class Receipt(Future):
        def add_done_callback(self, callback):
            super().add_done_callback(callback)
            attached.set()

    timer = MotionTimer()
    previous, current = Receipt(), Receipt()
    with ThreadPoolExecutor(max_workers=1) as pool:
        with timer._stream_scope():
            first = pool.submit(timer._wait_receipt, previous)
            try:
                assert attached.wait(1)
            finally:
                timer.cancel()
            assert first.result(timeout=1) is False
        attached.clear()
        with timer._stream_scope():
            awake = threading.Event()
            second = pool.submit(timer._wait_receipt, current, awake.set)
            try:
                assert attached.wait(1)
                previous.set_result(None)
                assert awake.wait(1) and not second.done()
            finally:
                current.set_result(None)
            assert second.result(timeout=1) is True


def test_failed_axis_still_waits_for_an_already_admitted_sibling():
    receipt = _PositionReceipt(2)
    failed, claimed = Future(), Future()
    assert receipt.begin_send(admitted=True)
    receipt.add(failed)
    failed.set_exception(CANError("first target failed"))
    assert not receipt.begin_send()
    assert receipt.begin_send(admitted=True)
    receipt.add(claimed)
    receipt.seal()
    assert not receipt.done()
    claimed.set_result(SendResult(SendOutcome.DISPATCHED, 1, 0, 0, 1))
    with pytest.raises(CANError, match="first target failed"):
        receipt.result(timeout=1)
    assert receipt.sent_frames == 1


def test_native_admission_applies_profile_and_fences_cancelled_waypoints():
    with stream_arm() as (arm, peer), ThreadPoolExecutor(max_workers=1) as pool:
        ready = threading.Event()
        future = pool.submit(
            stream,
            arm,
            [[0.001] * 7, [0.02] * 7],
            joint_profile=([0.0] * 7, [0.1] * 7, [1.0] * 7, [1.0] * 7),
            before_first_target=ready.set,
        )
        assert ready.wait(1)
        # First point needs sqrt(0.001 / 1.0) s, not just the nominal 10 ms.
        assert peer.recv(0.015) is None
        assert [peer.recv(1).arbitration_id for _ in range(7)] == list(range(51, 58))
        arm._motion_timer.cancel()
        future.result(timeout=1)
        assert peer.recv(0.25) is None


def test_native_stream_checks_full_path_and_drive_state_before_send():
    with stream_arm() as (arm, peer):
        with pytest.raises(ValidationError):
            stream(arm, [[0.0] * 7, [float("nan")] * 7])
        arm._motors[4]._enabled = False
        with pytest.raises(StateError, match="not enabled"):
            stream(arm, [[0.0] * 7])
        assert peer.recv(0.03) is None


def _stream_grid_interval(monkeypatch):
    # Seven axes in 5 ms need sub-millisecond wakeups. Keep two polling
    # rounds per waypoint on Windows, still within the native 10 ms grid.
    if sys.platform == "win32":
        monkeypatch.setattr(_stream, "WAYPOINT_INTERVAL", 0.02)
        return 0.01
    return 0.005


@pytest.mark.parametrize("slotted", [False, True])
def test_stream_window_preserves_order_receipts_and_preflight(monkeypatch, slotted):
    monkeypatch.setattr(_stream, "_WINDOW", 2)
    with stream_arm() as (arm, peer):
        dispatcher = arm._can_dispatcher
        slots = (
            start_feedback_slots(
                dispatcher, _stream_grid_interval(monkeypatch), arm._motors
            )
            if slotted
            else None
        )
        try:
            values = [[v * 0.001] * 7 for v in range(1, 8)]
            with pytest.raises(ValidationError):
                stream(arm, [*values, [3.0] * 7])
            assert peer.recv(0.02) is None
            stream(
                arm,
                values,
                settle=False,
                joint_profile=([0.0] * 7, [1.0] * 7, [100.0] * 7, [100.0] * 7),
            )
            receipt = dispatcher._last_target_receipt
            assert receipt.frame_count == receipt.sent_frames == 49
            assert not dispatcher._arm_cycle._plans
            for row in values:
                for motor, angle in zip(arm._motors, row):
                    frame = peer.recv(1)
                    assert frame.arbitration_id == motor._id
                    assert frame.data == motor._prepare_angle(angle).message.data
        finally:
            if slots:
                slots.close()


def test_slotted_native_linear_samples_are_read_once_per_row(monkeypatch):
    from linkerbot_arm.arm.common import _native_planning as native

    if not native.linear_samples:
        pytest.skip("native Cartesian path unavailable")
    values = [[i * 0.001] * 7 for i in range(1, 5)]
    samples, _ = native.linear_plan(
        [0.0] * 7,
        [0.0] * 6,
        [0.004] + [0.0] * 5,
        [1.0] * 4,
        [[], [], []],
        0.01,
        lambda *_: values,
        None,
        None,
        [],
        None,
        native=True,
    )
    rows = []
    sample = native.arm_path.__getitem__

    def observe(path, index):
        rows.append(index)
        return sample(path, index)

    monkeypatch.setattr(native.arm_path, "__getitem__", observe)
    with stream_arm() as (arm, peer):
        slots = start_feedback_slots(arm._can_dispatcher, 0.01, arm._motors)
        try:
            stream(arm, samples, settle=False)
            assert rows == list(range(len(values)))
            assert list(samples) == values
            for point in values:
                for motor, target in zip(arm._motors, point):
                    assert (
                        peer.recv(1).data == motor._prepare_angle(target).message.data
                    )
        finally:
            slots.close()


@pytest.mark.parametrize("close", [False, True])
def test_large_joint_stream_starts_and_cancels_without_materializing_path(
    monkeypatch, close
):
    with stream_arm() as (arm, peer), ThreadPoolExecutor(max_workers=1) as pool:
        path = plan_synchronized_joints(
            [0.0] * 7,
            [1.0] * 7,
            [[0.0001] * 7, [1.0] * 7, [1.0] * 7],
            cancelled=lambda: arm._motion_timer._wait_cancelled(0),
        )
        assert path.count >= 1_000_000
        cycle = arm._can_dispatcher._arm_cycle
        # Keep the bus worker running while the Python publisher is delayed.
        monkeypatch.setattr(arm._can_dispatcher._transport, "_cycle_notify", None)
        future = pool.submit(stream, arm, path)
        try:
            assert peer.recv(1).arbitration_id == 51
            with cycle._lock:
                _, buffered = next(iter(cycle._plans.values()))
                assert len(buffered) <= 2 * _stream._WINDOW
        finally:
            if close:
                arm._can_dispatcher.stop()
            else:
                arm._motion_timer.cancel()
        if close:
            with pytest.raises(CANError, match="delivery failed"):
                future.result(timeout=1)
        else:
            future.result(timeout=1)
        assert not arm._can_dispatcher._arm_cycle._plans


@pytest.mark.parametrize("status,fault", [(0, 0), (1, 8)])
def test_native_fault_between_waypoints_blocks_the_rest_of_the_stream(status, fault):
    with stream_arm(P7) as (arm, peer):
        cycle = arm._can_dispatcher._arm_cycle
        points = [[x] * 7 for x in (0.01, 0.02, 0.03)]
        frames = [
            [m._prepare_angle(a) for m, a in zip(arm._motors, point)]
            for point in points
        ]
        receipt = cycle.submit_stream(frames, 0.05, points, [])
        assert [peer.recv(1).arbitration_id for _ in range(7)] == list(range(51, 58))
        for state, code in ((status, fault), (1, 0)):
            peer.send(
                can.Message(
                    arbitration_id=57,
                    is_extended_id=False,
                    data=bytes([state, 0, 0, 0, 0, 0, code, 0]),
                )
            )
        with pytest.raises(CANError, match="disabled or faulted axis 57"):
            receipt.result(timeout=1)
        assert receipt.sent_frames == 7
        assert peer.recv(0.1) is None


def test_p7_native_feedback_grid_alternates_reads_and_position_targets(monkeypatch):
    with stream_arm(P7) as (arm, peer):
        arm._polling = False
        for motor in arm._motors[:5]:
            motor._probe_current_feedback = lambda: None
        # Isolate the read/target grid from the initial idle holds.
        for motor in arm._motors[5:]:
            motor._heartbeat_ready = False
        arm.start_polling(
            PollingPlan(joint_state_hz=1 / _stream_grid_interval(monkeypatch))
        )
        try:
            stream(arm, [[x] * 7 for x in (0.001, 0.002, 0.003)], settle=False)
            assert arm._can_dispatcher._last_target_receipt.sent_frames == 21
            reads, targets = set(), []
            while (frame := peer.recv(0)) is not None:
                if bytes(frame.data) in (b"\x08" + bytes(4), b"\xff" * 7 + b"\xfa"):
                    reads.add(frame.arbitration_id)
                else:
                    targets.append(frame.arbitration_id)
            assert reads == set(range(51, 58))
            assert targets == list(range(51, 58)) * 3
        finally:
            arm.stop_polling()


@pytest.mark.parametrize("interval", [None, 0.2])
def test_wrist_watchdog_does_not_skip_a_tick_after_slow_send(monkeypatch, interval):
    with stream_arm(P7) as (arm, peer):
        wrist = arm._motors[-1]
        original = VirtualBus.send
        delayed = False

        def slow_first_hold(bus, message, *args, **kwargs):
            nonlocal delayed
            if not delayed:
                delayed = True
                time.sleep(0.03)
            return original(bus, message, *args, **kwargs)

        monkeypatch.setattr(VirtualBus, "send", slow_first_hold)
        wrist._heartbeat_ready = True
        wrist._start_planned_polling(interval)
        try:
            first = peer.recv(1)
            second = peer.recv(0.32)
            assert first.arbitration_id == second.arbitration_id == 57
            assert first.data == second.data
            assert bytes(first.data) != b"\xff" * 7 + b"\xfa"
        finally:
            wrist.stop_polling()


def test_wrist_gain_refresh_preserves_unpublished_position():
    with stream_arm(P7) as (arm, peer):
        dispatcher = arm._can_dispatcher
        wrist = arm._motors[-1]
        slots = start_feedback_slots(dispatcher, 0.01, arm._motors)
        wrist._start_planned_polling(None)

        def wrist_command():
            deadline = time.monotonic() + 1
            while time.monotonic() < deadline:
                frame = peer.recv(0.05)
                if frame and frame.arbitration_id == 57 and frame.data[0] != 0xFF:
                    return bytes(frame.data)
            pytest.fail("missing wrist hold")

        try:
            initial = wrist_command()
            # Delay the Python publication worker, not the native sender.
            with dispatcher._arm_cycle._lock:
                arm.set_angles([0.0] * 6 + [0.8])
                commanded = wrist_command()
                assert wrist._control_angle.angle == 0
                arm.set_position_kds([1.0] * 7)
            dispatcher._last_target_receipt.result(timeout=1)
            hold = wrist_command()
            assert initial[:2] != commanded[:2] == hold[:2]
            assert hold == wrist._build_ptm_frame(0.8, v_ref=0.0)
        finally:
            wrist.stop_polling()
            slots.close()


@pytest.mark.parametrize("interrupt", [False, True])
def test_native_path_does_not_require_python_to_refill_a_window(monkeypatch, interrupt):
    from linkerbot_transport import _native

    if not hasattr(_native, "ArmPath"):
        pytest.skip("requires the native trajectory source")
    monkeypatch.setattr(_stream, "_WINDOW", 2)
    with stream_arm() as (arm, peer), ThreadPoolExecutor(max_workers=1) as pool:
        paused = threading.Event()
        resume = threading.Event()
        wait = arm._motion_timer._wait_receipt

        def stall_supervisor(receipt, guard=None):
            paused.set()
            assert resume.wait(3)
            return wait(receipt, guard)

        monkeypatch.setattr(arm._motion_timer, "_wait_receipt", stall_supervisor)
        values = [[n * 0.001] * 7 for n in range(1, 9)]
        future = pool.submit(stream, arm, values, settle=False)
        try:
            assert paused.wait(1)
            for row in values[:1] if interrupt else values:
                for motor, expected in zip(arm._motors, row):
                    frame = peer.recv(0.25)
                    assert frame is not None and frame.arbitration_id == motor._id
                    assert frame.data == motor._prepare_angle(expected).message.data
            if interrupt:
                # Stop sets this flag before it can take the Python admission
                # lock. The queued path must be revoked at that point.
                with arm._motion_timer._lock:
                    arm._motion_timer._event.request_cancel()
                    assert peer.recv(0.12) is None
        finally:
            resume.set()
        future.result(timeout=1)
        expected = values[0 if interrupt else -1]
        assert [m._control_angle.angle for m in arm._motors] == expected


def test_cancel_in_admission_hook_never_sends():
    with stream_arm() as (arm, peer):
        stream(arm, [[0.01] * 7], before_first_target=arm._motion_timer.cancel)
        assert peer.recv(0.05) is None


def test_stop_owns_path_even_before_python_submission_returns(monkeypatch):
    with stream_arm() as (arm, peer), ThreadPoolExecutor(max_workers=1) as pool:
        dispatcher = arm._can_dispatcher
        submitted, resume = threading.Event(), threading.Event()
        original = dispatcher._cancel_unstarted_latest_position

        def stalled():
            submitted.set()
            assert resume.wait(2)
            original()

        monkeypatch.setattr(dispatcher, "_cancel_unstarted_latest_position", stalled)
        monkeypatch.setattr(_stream, "WAYPOINT_INTERVAL", 0.08)
        future = pool.submit(stream, arm, [[0.01] * 7], settle=False)
        try:
            assert submitted.wait(1)
            # This is the same native cancellation signal issued before
            # software stop can take the Python motion lock.
            arm._motion_timer._event.request_cancel()
            assert peer.recv(0.2) is None
        finally:
            resume.set()
        future.result(timeout=1)


def test_error_after_native_path_admission_revokes_the_path(monkeypatch):
    monkeypatch.setattr(_stream, "WAYPOINT_INTERVAL", 0.15)
    with stream_arm(P7) as (arm, peer):

        def fail_reseed():
            raise StateError("cannot reset the external target")

        monkeypatch.setattr(arm, "_reset_stream_target", fail_reseed)
        with pytest.raises(StateError, match="cannot reset the external target"):
            stream(arm, [[0.05] * 7], settle=False)
        receipt = arm._can_dispatcher._last_target_receipt
        assert receipt.done() and receipt.sent_frames == 0
        assert peer.recv(0.2) is None


def test_p7_external_target_reseeds_after_owned_cartesian_stream():
    with stream_arm(P7) as (arm, peer):
        arm._stream_target_state = ([1.0] * 7, [0.1] * 7, monotonic() - 1)
        stream(arm, [[0.05] * 7], settle=False)
        assert all(peer.recv(1) for _ in range(7))
        arm.get_angles = lambda: [0.04] * 7
        arm._set_angles([0.6] * 7)
        assert arm._stream_target_state[:2] == ([0.04] * 7, [0.0] * 7)


def test_p7_limiter_resumes_from_measured_angles_after_queued_target_expires():
    with stream_arm(P7) as (arm, peer):
        dispatched = _PositionReceipt(7)
        arm._stream_target_state = ([0.3] * 7, [0.25] * 7, monotonic() - 1)
        arm._stream_target_receipt = dispatched
        dispatched.seal(CANError("position expired in the CAN queue"))
        arm.get_angles = lambda: [0.04] * 7
        arm._set_angles([0.6] * 7)
        assert arm._stream_target_state[:2] == ([0.04] * 7, [0.0] * 7)
        assert arm._stream_target_receipt is arm._can_dispatcher._last_target_receipt
        assert all(peer.recv(1) for _ in range(7))
