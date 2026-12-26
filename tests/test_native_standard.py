"""A7, P7 and H75 share one managed feedback cache per connection."""

import struct
from queue import Queue

import can
import pytest
from linkerbot_transport import _native

from linkerbot_arm import A7, H75, P7, PollingPlan, ValidationError
from linkerbot_arm.arm.a7.motor import A7Motor
from tests.test_native_arm_safety import virtual_arm, wait_until

pytestmark = pytest.mark.usefixtures("native_cycle_timer")


def report(model, mid):
    if model is H75:
        data = bytes.fromhex("94 01 00 00 e0 00 40 00")
    elif model is P7 and mid >= 56:
        data = bytes.fromhex("01 80 00 80 08 00 00 1e")
    else:
        data = bytes.fromhex("08 80 00 80 08 00 00 00")
    return can.Message(arbitration_id=mid, data=data, is_extended_id=False)


@pytest.mark.parametrize("model", [A7, P7, H75])
def test_standard_snapshot_batch_and_observer(model, monkeypatch):
    # Deleting the stand-alone constructor must not select another runtime.
    monkeypatch.delattr(_native, "ArmState")
    with virtual_arm(model) as (arm, dispatcher, peer):
        assert dispatcher._standard_state is dispatcher._device.state
        for motor in arm._motors:
            if model is H75:
                motor._combined_active = True
            elif isinstance(motor, A7Motor):
                monkeypatch.setattr(
                    motor,
                    "_read_register_float",
                    lambda op, timeout: -1 if op & 1 else 1,
                )
                motor._read_packed_ranges(0.1)
            else:
                motor.set_position_kp(37.0)
                motor.set_position_kd(1.5)
                motor.set_torque_ref(-0.75)

        def sample(previous):
            for mid in range(51, 58):
                peer.send(report(model, mid))
            current = arm.wait_for_snapshot(previous, 1)
            assert current.snapshot_sequence == previous.snapshot_sequence + 1
            assert dispatcher._standard_state.snapshot()[1] == current.captured_at
            return current

        assert dispatcher._feedback_handlers is not None
        first = sample(arm.get_snapshot())
        if model is H75:
            assert first.currents == (33.0,) * 7 and first.torques is None
            assert first.angles == pytest.approx([0.06283185307179587] * 7)
        else:
            assert first.torques and first.currents is None
            assert first.angles[0] == pytest.approx(1.0 / 65535)
            if model is P7:
                assert first.angles[-1] == pytest.approx(12.5 / 65535)
                assert arm._motors[-1].temperature.temperature == 30

        # Raw observers still see each physical packet, with no duplicate sample.
        raw = Queue()
        dispatcher.subscribe(raw.put_nowait)
        assert dispatcher._feedback_handlers is None
        second = sample(first)
        assert [raw.get(timeout=1).arbitration_id for _ in range(7)] == list(
            range(51, 58)
        )
        dispatcher.unsubscribe(raw.put_nowait)
        assert dispatcher._feedback_handlers is not None
        sample(second)
        assert raw.empty()

        with pytest.raises(ValidationError):
            arm.set_angles([0.0] * 6 + [2.1])
        assert peer.recv(0) is None
        target = [i * 0.01 for i in range(-3, 4)]
        expected = [
            motor._prepare_angle(angle).message
            for motor, angle in zip(arm._motors, target)
        ]
        arm.set_angles(target)
        for frame in expected:
            sent = peer.recv(1)
            assert sent.arbitration_id == frame.arbitration_id
            assert sent.data == frame.data
        assert [m.control_angle.angle for m in arm._motors] == target


def test_standard_register_snapshot_needs_all_fields_to_advance():
    state = _native.ArmState("a7", "left")
    for mid in range(61, 68):
        for op in (6, 5, 3):
            state.consume(mid, struct.pack("<Bf", op, 1.0), 1.0)
    assert state.snapshot()[0] == 1
    for mid in range(61, 68):
        for op in (6, 5, 3):
            value = float("nan") if (mid, op) == (67, 5) else 2.0
            state.consume(mid, struct.pack("<Bf", op, value), 2.0)
    assert state.snapshot(1) is None
    assert state.consume(67, struct.pack("<Bf", 5, 1.0), 1.5) is None
    state.consume(67, struct.pack("<Bf", 5, 2.0), 2.5)
    assert state.snapshot(1) == (2, 2.0, (2.0,) * 7, (2.0,) * 7, (2.0,) * 7)


def test_native_h75_scalar_polling_refreshes_public_measurements():
    with virtual_arm(H75) as (arm, _, peer):
        arm.start_polling(PollingPlan(current_hz=40, temperature_hz=40))
        expected = {(mid, op) for mid in range(51, 58) for op in (0x04, 0x5F)}
        replies = {0x04: b"\x04\x00\x80\x00\x00", 0x5F: b"\x5f\x23\x00"}
        for _ in range(56):
            query = peer.recv(0.25)
            assert query is not None and len(query.data) == 1
            mid, op = query.arbitration_id, query.data[0]
            assert 51 <= mid <= 57 and op in replies
            if (mid, op) in expected:
                peer.send(
                    can.Message(
                        arbitration_id=mid, data=replies[op], is_extended_id=False
                    )
                )
                expected.remove((mid, op))
            if not expected:
                break
        assert not expected

        def published():
            try:
                return (
                    arm.get_currents() == [16.5] * 7
                    and arm.get_temperatures() == [35.0] * 7
                )
            except AttributeError:
                return False  # At least one axis is still waiting on its first reply.

        wait_until(published)


def test_v1_register_samples_keep_independent_reception_times():
    with virtual_arm(A7) as (arm, dispatcher, peer):
        raw = Queue()
        dispatcher.subscribe(raw.put_nowait)
        for mid in range(51, 58):
            for op in (6, 5, 3):
                peer.send(
                    can.Message(
                        arbitration_id=mid,
                        data=struct.pack("<Bf", op, float(op)),
                        is_extended_id=False,
                    )
                )
        for _ in range(21):
            raw.get(timeout=1)
        sample = arm.get_snapshot()
        assert sample.angles == (6.0,) * 7
        assert sample.measured_speeds == (5.0,) * 7
        assert sample.torques == (3.0,) * 7
        old = arm._motors[-1]._feedback
        peer.send(
            can.Message(
                arbitration_id=57,
                data=struct.pack("<Bf", 5, 4.0),
                is_extended_id=False,
            )
        )
        raw.get(timeout=1)
        new = arm._motors[-1]._feedback
        assert new.velocity == 4.0
        assert new.velocity_received_at > old.velocity_received_at
        assert new.angle_received_at == old.angle_received_at
        assert new.torque_received_at == old.torque_received_at
        assert arm.get_snapshot() == sample
