"""Drive-state admission and polling ownership on isolated virtual CAN."""

import threading
import time
import uuid
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager, nullcontext
from types import SimpleNamespace

import can
import pytest
from can.interfaces.virtual import VirtualBus
from linkerbot_transport import SendOutcome, _native

from linkerbot_arm import A7, H75, P7, A7lite, ControlMode, PollingPlan, StateError
from linkerbot_arm._transport.can import ManagedCANDispatcher
from linkerbot_arm._transport.targets import start_feedback_slots
from linkerbot_arm.arm.h75.consts import BRAKE_JOINT_INDICES
from linkerbot_arm.arm.h75.motor import H75Motor
from linkerbot_arm.motion_timer import MotionTimer
from linkerbot_arm.relay import DataRelay
from tests.test_motion_batches import make_arm
from tests.test_native_lite import feedback

pytestmark = pytest.mark.usefixtures("native_cycle_timer")


@contextmanager
def virtual_arm(model, *, native_loopback=False):
    name = f"arm-safety-{uuid.uuid4().hex}"
    kind = "a7_lite" if model is A7lite else model.__name__.lower()
    backend = "fake" if native_loopback else "virtual"
    peer_context = nullcontext() if native_loopback else VirtualBus(channel=name)
    with (
        peer_context as peer,
        ManagedCANDispatcher(name, backend, kind, "right") as dispatcher,
    ):
        if model is H75:
            arm = H75.__new__(H75)
            arm._brake_count = len(BRAKE_JOINT_INDICES)
            arm._can_dispatcher = dispatcher
            arm._motors = [H75Motor(mid, dispatcher) for mid in range(51, 58)]
            arm._motion_timer = MotionTimer()
            arm._control_mode = ControlMode.PP
            arm._kx = SimpleNamespace(get_joint_limits=lambda: [(-2, 2)] * 7)
            for motor in arm._motors:
                motor._brake_release_revision = motor._disabled_revision
        else:
            arm = make_arm(model, dispatcher)
        if model is A7lite:
            arm._control_modes = [ControlMode.PP] * 7
        arm._closed = arm._polling = False
        for motor in arm._motors:
            motor._enabled = True
        try:
            yield arm, dispatcher, peer
        finally:
            arm.stop_polling()


def wait_until(condition):
    deadline = time.monotonic() + 1
    while not condition():
        assert time.monotonic() < deadline
        time.sleep(0.001)


def test_native_h75_disable_sends_all_status_queries_and_only_locks_two_brakes(
    monkeypatch,
):
    with virtual_arm(H75) as (arm, _, peer), ThreadPoolExecutor(max_workers=1) as pool:

        def forbidden(*args, **kwargs):
            pytest.fail("managed H75 disable fell back to the Python register relay")

        monkeypatch.setattr(DataRelay, "try_request", forbidden)
        stopped = pool.submit(arm.disable)
        expected = [(mid, b"\xf4\x00") for mid in range(51, 53)]
        expected += [(mid, b"\x2a\x00") for mid in range(51, 58)]
        expected += [(mid, b"\x2b") for mid in range(51, 58)]
        for mid, payload in expected:
            message = peer.recv(0.5)
            assert message is not None
            assert (message.arbitration_id, bytes(message.data)) == (mid, payload)
        for mid in reversed(range(51, 58)):
            peer.send(
                can.Message(arbitration_id=mid, is_extended_id=False, data=b"\x2b\x00")
            )
        stopped.result(timeout=1)
        assert all(motor.enabled is False for motor in arm._motors)
        assert peer.recv(0.02) is None


def test_native_h75_hold_waits_for_post_query_position_publication(monkeypatch):
    from linkerbot_arm.arm.h75.motor import SensorType

    with (
        virtual_arm(H75) as (arm, dispatcher, peer),
        ThreadPoolExecutor(max_workers=1) as pool,
    ):
        motor = arm._motors[0]
        blocked, resume, waiting = (
            threading.Event(),
            threading.Event(),
            threading.Event(),
        )

        def pause(msg):
            if bytes(msg.data) == b"\x55\x06":
                blocked.set()
                assert resume.wait(2)

        def forbidden(*args, **kwargs):
            pytest.fail("managed H75 hold used the Python checked writer")

        wait = motor._wait_status

        def publishing(*args):
            waiting.set()
            return wait(*args)

        dispatcher.subscribe(pause)
        monkeypatch.setattr(motor, "_wait_status", publishing)
        monkeypatch.setattr(motor, "_send_checked", forbidden)
        try:
            peer.send(
                can.Message(arbitration_id=51, is_extended_id=False, data=b"\x55\x06")
            )
            assert blocked.wait(1)
            result = pool.submit(motor._read_register, SensorType.POSITION)
            assert bytes(peer.recv(0.5).data) == b"\x06"
            peer.send(
                can.Message(
                    arbitration_id=51,
                    is_extended_id=False,
                    data=b"\x06\x00\x01\x00\x00",
                )
            )
            assert waiting.wait(0.5)
            assert not result.done()
            resume.set()
            assert result.result(0.5) == b"\x00\x01\x00\x00"
            angle = motor._fresh_position(max_age_s=0.5, complete=False)
            target = motor._prepare_angle(angle)
            motor._write_hold(target.message.data)
            frame = peer.recv(0.5)
            assert frame.arbitration_id == 51 and frame.data == target.message.data
        finally:
            resume.set()


def test_owned_path_exception_after_native_admission_revokes_before_returning(
    monkeypatch, caplog
):
    with virtual_arm(A7lite) as (arm, dispatcher, peer):
        cycle = dispatcher._arm_cycle
        timer = arm._motion_timer
        path = _native.ArmPath(
            dispatcher._lite_state,
            [[0.1] * 7],
            [motor._id for motor in arm._motors],
            None,
        )
        assert path.preflight(timer._event)
        submit = type(path).submit_owned
        original = RuntimeError("admission result interrupted")

        def interrupted(*args, **kwargs):
            assert submit(*args, **kwargs)
            raise original

        with monkeypatch.context() as patch:
            patch.setattr(type(path), "submit_owned", interrupted)
            with pytest.raises(RuntimeError) as caught, timer._stream_scope():
                cycle.submit_path(path, arm._motors, 5.0, [], timer._event)
            assert caught.value is original
        with cycle._lock:
            cycle._drain()
            assert not cycle._plans
        assert dispatcher._last_target_receipt is None
        assert peer.recv(0.02) is None
        assert "KeyError" not in caplog.text

        with timer._stream_scope():
            receipt = cycle.submit_path(path, arm._motors, 0.01, [], timer._event)
            assert receipt.result(timeout=1).outcome is SendOutcome.DISPATCHED
            timer._event.clear_stream(id(receipt))
        assert [peer.recv(0.2).arbitration_id & 255 for _ in arm._motors] == list(
            range(51, 58)
        )
        assert peer.recv(0.02) is None


@pytest.mark.parametrize("mode", ["latest", "fifo", "slot", "stream"])
def test_native_fault_precedes_python_publication_and_healthy_sample_reopens(
    mode, monkeypatch
):
    with virtual_arm(A7lite) as (arm, dispatcher, peer):
        blocked, resume = threading.Event(), threading.Event()
        cycle = dispatcher._arm_cycle
        slots = (
            start_feedback_slots(dispatcher, 0.01, arm._motors)
            if mode == "slot"
            else None
        )

        def pause(msg):
            if msg.arbitration_id == 0x110033FD:
                blocked.set()
                resume.wait(3)

        def inject_fault():
            peer.send(feedback(51, fault=1))
            wait_until(lambda: dispatcher._route._inbox.health()[3] == 1)

        def command():
            if mode == "stream":
                point = [motor._prepare_angle(0.0) for motor in arm._motors]
                return cycle.submit_stream([point], 0.01, [[0.0] * 7], [])
            if mode == "fifo":
                arm.set_joint_angles({1: 0.0})
            else:
                arm.set_angles([0.0] * 7)
            return dispatcher._last_target_receipt

        dispatcher.subscribe(pause)
        try:
            peer.send(
                can.Message(
                    arbitration_id=0x110033FD, is_extended_id=True, data=bytes(8)
                )
            )
            assert blocked.wait(1)
            if mode in ("latest", "fifo"):
                # Deliver a fault after the Python admission checks but just
                # before NativeEndpoint submits the encoded frames.
                submit = dispatcher._tx.submit

                def delayed_submit(*args, **kwargs):
                    inject_fault()
                    monkeypatch.setattr(dispatcher._tx, "submit", submit)
                    return submit(*args, **kwargs)

                monkeypatch.setattr(dispatcher._tx, "submit", delayed_submit)
            else:
                inject_fault()
            with pytest.raises(StateError, match="faulted axis 51"):
                command()
            assert dispatcher._last_target_receipt is None
            assert peer.recv(0.025) is None
            # Still blocked after the independent observer has drained.
            with pytest.raises(StateError, match="faulted axis 51"):
                command()
            peer.send(feedback(51))
            wait_until(lambda: dispatcher._route._inbox.health()[3] == 2)
            assert command().result(timeout=1).outcome is SendOutcome.DISPATCHED
            expected = [51] if mode == "fifo" else list(range(51, 58))
            assert [peer.recv(1).arbitration_id & 255 for _ in expected] == expected
            assert peer.recv(0.01) is None
        finally:
            resume.set()
            if slots:
                slots.close()


def test_h75_reenable_cannot_renew_brake_permission_before_python_receives_fault(
    monkeypatch,
):
    with virtual_arm(H75) as (arm, dispatcher, peer):
        motor = arm._motors[0]

        def forbidden(*args, **kwargs):
            pytest.fail("managed H75 brake command fell back to Python checked send")

        monkeypatch.setattr(motor, "_send_checked", forbidden)
        motor.release_brake()
        assert bytes(peer.recv(1).data) == b"\xf4\x01"
        blocked, resume = threading.Event(), threading.Event()

        def pause(msg):
            if msg.data[0] == 0x55:
                blocked.set()
                resume.wait(3)

        dispatcher.subscribe(pause)
        try:

            def report(op, value):
                peer.send(
                    can.Message(
                        arbitration_id=51, is_extended_id=False, data=[op, value]
                    )
                )

            report(0x55, 6)
            assert blocked.wait(1)
            report(0x2B, 0)
            report(0x2B, 1)
            wait_until(lambda: dispatcher._route._inbox.health()[3] == 2)
            assert (
                motor._brake_release_sent
            )  # The caller's cache is intentionally stale.
            with pytest.raises(StateError, match="faulted axis 51"):
                arm.set_angles([0.0] * 7)
            assert peer.recv(0.02) is None
        finally:
            resume.set()
        wait_until(lambda: motor._enable_feedback and motor._enable_feedback.enabled)
        assert not motor._brake_release_sent
        motor.release_brake()
        assert bytes(peer.recv(1).data) == b"\xf4\x01"
        arm.set_angles([0.0] * 7)
        assert [peer.recv(1).arbitration_id for _ in range(7)] == list(range(51, 58))
        motor.lock_brake()
        assert bytes(peer.recv(1).data) == b"\xf4\x00"
        assert not motor._brake_release_sent


def test_disabled_reference_seed_and_stop_hold_do_not_reopen_motion():
    with virtual_arm(A7lite) as (arm, dispatcher, peer):
        disabled = feedback(51)
        disabled.arbitration_id &= ~(3 << 22)
        peer.send(disabled)
        motor = arm._motors[0]
        wait_until(lambda: motor._type2_sample[0] == 1)
        with pytest.raises(StateError, match="faulted axis 51"):
            motor.set_angle(0.0)
        reference = motor._prepare_angle(motor.angle.angle).message
        with arm._enable_scope():
            assert arm._seed_enable_positions([0]) == [0]
        assert peer.recv(1).data == reference.data
        dispatcher.cancel_motion_targets()
        with arm._holding_targets():
            arm._hold_joint(motor, ControlMode.PP)
        assert peer.recv(1).data == reference.data
        dispatcher.resume_motion_targets()
        with pytest.raises(StateError, match="faulted axis 51"):
            motor.set_angle(0.0)
        assert peer.recv(0.01) is None


@pytest.fixture
def held_writer(monkeypatch):
    entered, release = threading.Event(), threading.Event()
    send = VirtualBus.send

    def blocked(bus, msg, *args, **kwargs):
        if bytes(msg.data) == b"block":
            entered.set()
            assert release.wait(3)
        return send(bus, msg, *args, **kwargs)

    monkeypatch.setattr(VirtualBus, "send", blocked)
    return entered, release


@pytest.mark.parametrize("count", [1, 2])
def test_cancel_unsent_wrist_path_preserves_last_hold(held_writer, count):
    from linkerbot_arm.arm.common._stream import stream_positions

    entered, release = held_writer
    with (
        virtual_arm(P7) as (arm, dispatcher, peer),
        ThreadPoolExecutor(max_workers=1) as pool,
    ):
        wrist = arm._motors[-1]
        wrist._start_planned_polling(None)

        def move():
            with arm._motion_timer._stream_scope():
                stream_positions(arm, [[0.02] * 7] * count)

        try:
            first_hold = peer.recv(1)
            assert first_hold.arbitration_id == 57
            dispatcher.send(
                can.Message(arbitration_id=51, is_extended_id=False, data=b"block")
            )
            assert entered.wait(1)
            future = pool.submit(move)
            wait_until(lambda: hasattr(wrist, "_target_receipt"))
            assert wrist._target_receipt.claimed_order is None
            arm._motion_timer.cancel()
            future.result(timeout=1)
            receipt = dispatcher._last_target_receipt
            assert receipt.exception(timeout=1) is not None
            assert receipt.sent_frames == 0
            assert all(m.control_angle.angle == 0 for m in arm._motors)
            release.set()
            assert bytes(peer.recv(1).data) == b"block"
            resumed = peer.recv(0.6)
            assert resumed.arbitration_id == 57 and resumed.data == first_hold.data
        finally:
            release.set()
            wrist.stop_polling()


def test_wrist_enable_does_not_seed_from_a_late_previous_receipt(monkeypatch):
    with (
        virtual_arm(P7) as (arm, dispatcher, peer),
        ThreadPoolExecutor(max_workers=1) as pool,
    ):
        wrist = arm._motors[-1]
        cycle = dispatcher._arm_cycle
        entered, release = threading.Event(), threading.Event()
        send = wrist._write_enable

        def enable(data):
            entered.set()
            assert release.wait(2)
            send(data)

        monkeypatch.setattr(wrist, "_write_enable", enable)
        try:
            # Delay publication of an already issued target until enable owns
            # the watchdog. The last measured angle is still zero.
            with cycle._lock:
                target = wrist._prepare_angle(0.8)
                receipt = cycle.submit_stream([[target]], 0.01, [[0.8]], [])
                assert peer.recv(1).data == target.message.data
                wait_until(lambda: not dispatcher._tx.get_health().in_flight)
                assert wrist.control_angle.angle == 0
                future = pool.submit(wrist.enable)
                assert entered.wait(1)
            receipt.result(timeout=1)
            assert wrist.control_angle.angle == 0.8
            release.set()
            future.result(timeout=1)
            assert peer.recv(1).data == b"\xff" * 7 + b"\xfc"
            wrist._start_planned_polling(None)
            assert peer.recv(1).data == wrist._build_ptm_frame(0.0, v_ref=0.0)
        finally:
            release.set()
            wrist.stop_polling()


def test_native_p7_status_observes_post_send_feedback_without_python_writer(
    monkeypatch,
):
    from linkerbot_arm.arm.p7 import motor_v2

    def forbidden(*args, **kwargs):
        pytest.fail("managed P7 state poll fell back to Python checked send")

    with virtual_arm(P7) as (arm, _, peer), ThreadPoolExecutor(max_workers=1) as pool:
        wrist = arm._motors[-1]
        monkeypatch.setattr(motor_v2, "_send_motor_control", forbidden)
        future = pool.submit(wrist._query_enable_state)
        request = peer.recv(0.5)
        assert request is not None
        assert request.arbitration_id == wrist._id
        assert bytes(request.data) == motor_v2._QUERY_MOTOR_STATE
        peer.send(
            can.Message(arbitration_id=wrist._id, is_extended_id=False, data=bytes(8))
        )
        assert future.result(1).enabled is False


@pytest.mark.parametrize("model", [A7, P7, H75])
def test_disable_revokes_all_pending_direct_batches_only_on_affected_axis(
    model, held_writer
):
    entered, release = held_writer
    with virtual_arm(model) as (arm, dispatcher, peer):
        mid = 57 if model is P7 else 51
        try:
            dispatcher.send(
                can.Message(arbitration_id=51, is_extended_id=False, data=b"block")
            )
            assert entered.wait(1)
            receipts = []
            for _ in range(2):
                arm.set_joint_angles({mid - 50: 0.0})
                receipts.append(dispatcher._last_target_receipt)
            arm.set_joint_angles({2: 0.0})
            other = dispatcher._last_target_receipt
            data = bytes(8) if model is P7 else bytes([0x2B, 0])
            peer.send(can.Message(arbitration_id=mid, is_extended_id=False, data=data))
            for receipt in receipts:
                assert receipt.exception(timeout=1) is not None
                assert receipt.sent_frames == 0
            assert not other.done()
        finally:
            release.set()
        assert other.result(timeout=1).outcome is SendOutcome.DISPATCHED
        assert bytes(peer.recv(1).data) == b"block"
        assert peer.recv(1).arbitration_id == 52
        assert peer.recv(0.01) is None


def test_writer_does_not_claim_queued_target_after_published_disable(held_writer):
    entered, release = held_writer
    with virtual_arm(A7) as (arm, dispatcher, peer):
        published = threading.Event()
        dispatcher.subscribe(lambda _msg: published.set())
        try:
            dispatcher.send(
                can.Message(arbitration_id=51, is_extended_id=False, data=b"block")
            )
            assert entered.wait(1)
            arm.set_joint_angles({1: 0.5})
            receipt = dispatcher._last_target_receipt
            # No polling plan: let the native scheduler enter its idle wait.
            time.sleep(0.002)
            peer.send(
                can.Message(arbitration_id=51, is_extended_id=False, data=b"\x2b\x00")
            )
            assert published.wait(1)
        finally:
            # Do not wait for cancellation before the writer becomes runnable.
            release.set()
        assert receipt.exception(timeout=1) is not None
        assert receipt.claimed_at_s is None and receipt.sent_frames == 0
        assert bytes(peer.recv(1).data) == b"block"
        assert peer.recv(0.01) is None


@pytest.mark.parametrize("slotted", [True, False])
def test_fault_revokes_last_native_ticket_after_plan_publication(slotted, held_writer):
    entered, release = held_writer
    with virtual_arm(A7) as (arm, dispatcher, peer):
        cycle = dispatcher._arm_cycle
        motor = arm._motors[0]
        slots = start_feedback_slots(dispatcher, 0.01, arm._motors) if slotted else None
        try:
            dispatcher.send(
                can.Message(arbitration_id=51, is_extended_id=False, data=b"block")
            )
            assert entered.wait(1)
            point = [motor._prepare_angle(0.0)]
            if slots:
                receipt = cycle.submit(point)
            else:
                receipt = cycle.submit_stream([point], 0.01, [[0.0]], [])
            wait_until(lambda: hasattr(motor, "_target_receipt") and not cycle._plans)
            peer.send(
                can.Message(
                    arbitration_id=51, is_extended_id=False, data=bytes([0x2B, 0])
                )
            )
            assert receipt.exception(timeout=1) is not None
            assert receipt.sent_frames == 0
            assert motor._target_receipt.ticket.result()[0] == "cancelled"
        finally:
            release.set()
            if slots:
                slots.close()
        assert bytes(peer.recv(1).data) == b"block"
        assert peer.recv(0.01) is None


@pytest.mark.parametrize("model", [A7, P7, H75])
def test_concurrent_stop_and_replacement_keep_one_grid(model, monkeypatch):
    # The 10 ms replacement grid must dispatch even while Python is busy.
    # No simulated peer is needed here; use the native loopback so that
    # python-can cannot block the writer waiting for the GIL.
    with (
        virtual_arm(model, native_loopback=True) as (arm, dispatcher, _),
        ThreadPoolExecutor(max_workers=2) as pool,
    ):
        for motor in arm._motors:
            if isinstance(motor, H75Motor):
                monkeypatch.setattr(motor, "_read_register", lambda *args: bytes(7))
            elif hasattr(motor, "_probe_current_feedback"):
                monkeypatch.setattr(motor, "_probe_current_feedback", lambda: None)
            else:
                motor._heartbeat_ready = False
        arm.start_polling(PollingPlan(joint_state_hz=200))
        old = dispatcher._feedback_slots
        entered, started, resume = (
            threading.Event(),
            threading.Event(),
            threading.Event(),
        )
        close = old.close

        def delayed_close():
            entered.set()
            assert resume.wait(3)
            close()

        def replace():
            started.set()
            arm.start_polling(PollingPlan(joint_state_hz=100))

        monkeypatch.setattr(old, "close", delayed_close)
        stopping = pool.submit(arm.stop_polling)
        try:
            assert entered.wait(1)
            replacing = pool.submit(replace)
            assert started.wait(1)
            assert not replacing.done()
        finally:
            resume.set()
        stopping.result(timeout=1)
        replacing.result(timeout=1)
        replacement = dispatcher._feedback_slots
        assert replacement is not old and arm._polling
        close()  # A second cleanup of the old owner cannot unpublish the new grid.
        assert dispatcher._feedback_slots is replacement
        arm.set_angles([0.0] * 7)
        receipt = dispatcher._last_target_receipt
        assert receipt.result(timeout=1).outcome is SendOutcome.DISPATCHED
        assert receipt.sent_frames == 7


def test_native_poll_and_checked_send_run_while_observer_is_blocked():
    with virtual_arm(A7) as (arm, dispatcher, peer):
        motor = arm._motors[0]
        entered, release = threading.Event(), threading.Event()

        def slow(_):
            entered.set()
            assert release.wait(2)

        dispatcher.subscribe(slow)
        try:
            peer.send(
                can.Message(arbitration_id=51, data=[0x55, 5], is_extended_id=False)
            )
            assert entered.wait(1)
            dispatcher._arm_cycle.poll_drive(motor, None, {6: 0.01}, None)
            # Native device must dispatch periodic reads and an independent
            # checked action while the Python feedback callback is blocked.
            assert bytes(peer.recv(1).data) == b"\x06"
            assert bytes(peer.recv(1).data) == b"\x06"
            motor.set_velocity(0.5)
            for _ in range(20):
                frame = peer.recv(1)
                if bytes(frame.data) == b"\x1f\x00\x00\x00\x3f":
                    break
            else:
                pytest.fail(
                    "checked send did not reach virtual CAN while observer was blocked"
                )
        finally:
            release.set()
            dispatcher._arm_cycle.remove(motor)
