"""A7 Lite polling and target replacement on the native virtual CAN session."""

import time
import uuid
from collections import Counter
from types import SimpleNamespace

import pytest
from can.interfaces.virtual import VirtualBus

from linkerbot_arm import A7lite, ControlMode, PollingPlan, StateError, ValidationError
from linkerbot_arm._transport.can import ManagedCANDispatcher
from tests.test_motion_batches import make_arm
from tests.test_native_lite import feedback

_IDS = tuple(range(51, 58))
_REPORT_OFF = bytes.fromhex("0102030405060000")


@pytest.fixture
def polling_bus(monkeypatch, native_cycle_timer):
    channel = f"lite-polling-{uuid.uuid4().hex}"
    with (
        VirtualBus(channel=channel) as peer,
        ManagedCANDispatcher(channel, "virtual", "a7_lite", "right") as dispatcher,
    ):
        arm = make_arm(A7lite, dispatcher)
        arm._closed = arm._polling = False
        arm._control_modes = [ControlMode.PP] * 7
        counts, sent = Counter(), []
        rig = SimpleNamespace(
            arm=arm, dispatcher=dispatcher, counts=counts, sent=sent, reply=None
        )
        send = VirtualBus.send

        def respond(bus, message, *args, **kwargs):
            result = send(bus, message, *args, **kwargs)
            if bus is not peer:
                kind, mid = message.arbitration_id >> 24, message.arbitration_id & 255
                sent.append(message)
                counts[mid, kind] += 1
                reply = (
                    rig.reply(mid, kind, counts[mid, kind])
                    if rig.reply
                    else feedback(mid)
                )
                if reply is not None:
                    send(peer, reply)
            return result

        monkeypatch.setattr(VirtualBus, "send", respond)
        try:
            yield rig
        finally:
            arm.stop_polling()


def wait_for(done, timeout=1.0):
    end = time.monotonic() + timeout
    while not done():
        assert time.monotonic() < end, "native polling did not make progress"
        time.sleep(0.001)


def test_native_plan_rejection_leaves_polling_intact(polling_bus):
    arm, dispatcher = polling_bus.arm, polling_bus.dispatcher
    arm.start_polling(PollingPlan(joint_state_hz=100))
    slots = dispatcher._feedback_slots

    with pytest.raises(
        ValidationError, match="A7 Lite: temperature_hz must not exceed 500 Hz"
    ):
        arm.start_polling(PollingPlan(temperature_hz=501))
    with pytest.raises(ValidationError, match="measured current"):
        arm.start_polling(PollingPlan(joint_state_hz=100, current_hz=50))
    for args, kwargs in [
        ((), {}),
        ((400,), {}),
        (({0x06: 0.01},), {}),
        ((), {"intervals": {}}),
    ]:
        with pytest.raises(TypeError):
            arm.start_polling(*args, **kwargs)

    assert dispatcher._feedback_slots is slots
    wait_for(lambda: all(polling_bus.counts[mid, 24] >= 4 for mid in _IDS))


def test_type2_stream_reuses_temperature_and_stops_without_report_on(polling_bus):
    arm, dispatcher = polling_bus.arm, polling_bus.dispatcher
    arm.start_polling(PollingPlan(joint_state_hz=100, temperature_hz=1))
    assert dispatcher._feedback_slots.interval_s == 0.01
    wait_for(lambda: all(polling_bus.counts[mid, 24] >= 4 for mid in _IDS))
    assert arm._read_feedback().is_fresh(0.5)
    assert arm.get_temperatures() == [30.0] * 7

    arm.start_polling(PollingPlan(temperature_hz=50))
    assert dispatcher._feedback_slots is None  # No grid to gate position writes.
    baseline = polling_bus.counts.copy()
    wait_for(
        lambda: all(
            polling_bus.counts[mid, 24] >= baseline[mid, 24] + 3 for mid in _IDS
        )
    )

    arm.start_polling(PollingPlan())
    # A previously claimed physical write can complete while stop returns.
    time.sleep(0.03)
    count = len(polling_bus.sent)
    time.sleep(0.06)
    assert len(polling_bus.sent) == count
    assert not arm._polling and dispatcher._feedback_slots is None
    assert all(bytes(m.data) == _REPORT_OFF for m in polling_bus.sent)


@pytest.mark.parametrize(
    "bad_reply", ["no_reply", "type24", "wrong_destination", "only_first"]
)
def test_unsupported_firmware_fails_without_enabling_reports(polling_bus, bad_reply):
    def reply(mid, kind, run):
        assert kind == 24
        if mid != 54:
            return feedback(mid)
        if bad_reply == "type24":
            return feedback(mid, kind=24)
        if bad_reply == "wrong_destination":
            return feedback(mid, destination=0)
        if bad_reply == "only_first" and run == 1:
            return feedback(mid)
        return None

    polling_bus.reply = reply
    arm, dispatcher = polling_bus.arm, polling_bus.dispatcher
    with pytest.raises(StateError, match=r"Motor 54 .*acknowledge"):
        arm.start_polling(PollingPlan(joint_state_hz=300))
    assert not arm._polling and dispatcher._feedback_slots is None
    assert all(bytes(m.data) == _REPORT_OFF for m in polling_bus.sent)


def test_native_grid_sends_all_target_axes_and_keeps_querying_after_lost_feedback(
    polling_bus,
):
    arm, dispatcher = polling_bus.arm, polling_bus.dispatcher
    # Respond during startup and drop all later responses from one axis. The
    # missing axis must keep being probed but cannot publish a newer sample.
    polling_bus.reply = lambda mid, kind, run: (
        feedback(mid) if mid != 51 or (kind == 24 and run <= 2) else None
    )
    arm.start_polling(PollingPlan(joint_state_hz=100))
    old = arm._motors[0]._type2_sample
    arm.set_angles([0.1] * 7)
    receipt = dispatcher._last_target_receipt
    receipt.result(timeout=1)
    assert receipt.sent_frames == 7
    assert {mid: polling_bus.counts[mid, 18] for mid in _IDS} == dict.fromkeys(_IDS, 1)
    baseline = polling_bus.counts[51, 24]
    wait_for(lambda: polling_bus.counts[51, 24] >= baseline + 2)
    assert arm._motors[0]._type2_sample == old


def test_native_non_slotted_type2_only_credits_an_extra_reply_once(polling_bus):
    arm, dispatcher = polling_bus.arm, polling_bus.dispatcher
    rounds = []

    def reply(mid, kind, run):
        if kind == 18:
            # The wire has no sequence number. J1's outstanding query was
            # answered; J2 still owes the reply that was dropped below.
            return feedback(mid) if mid in (51, 52) else None
        assert kind == 24
        if mid == 57 and run in (4, 5):
            rounds.append(polling_bus.counts.copy())
        if mid == 52 and run == 3:  # Two report-OFF exchanges precede polling.
            return None
        return feedback(mid)

    polling_bus.reply = reply
    arm.start_polling(PollingPlan(temperature_hz=2))
    assert dispatcher._feedback_slots is None
    wait_for(lambda: polling_bus.counts[52, 24] == 3)
    arm.set_angles([0.1] * 7)
    dispatcher._last_target_receipt.result(timeout=1)

    # Capture the actual wire counts at the last joint of each round. No
    # inference from a sleep or a lack of frames within a host-side interval.
    wait_for(lambda: len(rounds) == 2, timeout=3)
    assert [rounds[0][mid, 24] for mid in _IDS] == [3, 4, 4, 4, 4, 4, 4]
    assert [rounds[1][mid, 24] for mid in _IDS] == [4, 5, 5, 5, 5, 5, 5]
