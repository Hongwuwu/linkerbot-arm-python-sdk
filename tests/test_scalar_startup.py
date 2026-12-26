"""Exercise A7/H75 public startup through the native primary receiver."""

import math
import struct
import uuid

import can
import pytest
from can.interfaces.virtual import VirtualBus
from linkerbot_transport._native_tx import monotonic

from linkerbot_arm import A7, H75, P7, StateError, TimeoutError
from linkerbot_arm._transport.can import ManagedCANDispatcher
from linkerbot_arm.arm.a7.motor import A7Motor
from linkerbot_arm.arm.h75.motor import H75Motor
from linkerbot_arm.arm.p7.motor_v2 import MotorV2


@pytest.mark.parametrize("cls", [A7, H75])
@pytest.mark.parametrize("side,first", [("left", 61), ("right", 51)])
@pytest.mark.parametrize(
    "case",
    ["normal", "missing_axis", "parameter_timeout", "invalid_enable", "invalidated"],
)
def test_public_scalar_startup_uses_native_wire(cls, side, first, case, monkeypatch):
    pytest.importorskip("pinocchio")
    channel = "scalar-startup-" + uuid.uuid4().hex
    h75 = cls is H75
    model = "h75" if h75 else "a7"
    motor = H75Motor if h75 else A7Motor
    handshake = 0 if h75 else 1
    legacy_send = VirtualBus.send
    measured = (0x06, 0x04 if h75 else 0x03, 0x05, 0x5F)
    # H75 requests current before speed. A7 requests speed before torque.
    registers = (
        (0x06, 0x04, 0x05, 0x5F, 0x2B)
        if h75
        else (0x06, 0x05, 0x03, 0x5F, 0x2B, 0x06, 0x1C)
    ) + (0x1D, 0x19, 0x17, 0x18)
    optional = () if h75 else tuple(range(0xA8, 0xAE))
    frames = []

    def forbidden(*args, **kwargs):
        pytest.fail("The public constructor used a Python startup relay")

    monkeypatch.setattr(cls, "_check_motors", forbidden, raising=False)
    monkeypatch.setattr(motor, "read_initial_state", forbidden)
    monkeypatch.setattr(motor, "_read_register", forbidden)

    with VirtualBus(channel=channel) as peer:

        def respond(bus, frame, *args, **kwargs):
            result = legacy_send(bus, frame, *args, **kwargs)
            if bus is peer:
                return result
            mid, op = frame.arbitration_id, frame.data[0]
            assert not frame.is_extended_id and len(frame.data) == 1
            assert first <= mid < first + 7
            frames.append((mid, op))
            if case == "missing_axis" and mid == first + 6:
                return result
            if case == "parameter_timeout" and op == 0x1D:
                return result
            if case == "invalidated" and op == 0x1D and mid == first + 1:
                # An invalid status or measurement supersedes an earlier valid sample.
                invalid = (
                    b"\x2b\x09" if h75 else b"\x06" + struct.pack("<f", float("nan"))
                )
                legacy_send(
                    peer,
                    can.Message(
                        arbitration_id=first, data=invalid, is_extended_id=False
                    ),
                )
            if case == "normal" and op == 0x1D:
                # A drive may update again while we are reading gains or the next axis.
                for axis, value in [(mid, 0.375), (mid - 1, 0.5)]:
                    if axis >= first:
                        position = (
                            struct.pack(">i", int(value * (1 << 24)))
                            if h75
                            else struct.pack("<f", value)
                        )
                        legacy_send(
                            peer,
                            can.Message(
                                arbitration_id=axis,
                                data=b"\x06" + position,
                                is_extended_id=False,
                            ),
                        )
            if op in (handshake, 0x2B):
                data = b"\x09" if case == "invalid_enable" and op == 0x2B else b"\x00"
            elif h75 and op == 0x5F:
                data = b"\x1f\x00"
            else:
                assert op in registers or op in optional
                value = (
                    31
                    if op == 0x5F
                    else 4
                    if op in optional and op % 2 == 0
                    else -4
                    if op in optional
                    else 0.25
                    if op in measured
                    else 0.5
                )
                data = (
                    struct.pack(">i", int(value * (1 << 24)))
                    if h75
                    else struct.pack("<f", value)
                )
            legacy_send(
                peer,
                can.Message(
                    arbitration_id=mid, data=bytes([op]) + data, is_extended_id=False
                ),
            )
            return result

        monkeypatch.setattr(VirtualBus, "send", respond)
        if case == "normal":
            started = monotonic()
            with cls(side, channel, "virtual") as arm:
                readings = [0.5] * 6 + [0.375]
                angles = (
                    [math.tau * v / m.gear_ratio for v, m in zip(readings, arm._motors)]
                    if h75
                    else readings
                )
                assert arm.get_angles() == pytest.approx(angles)
                if not h75:
                    assert arm.get_control_angles() == [0.25] * 7
                assert arm.get_temperatures() == [31] * 7
                assert arm.get_snapshot().angles == pytest.approx(angles)
                assert started <= arm.get_snapshot().captured_at <= monotonic()
                assert [m.position_kp for m in arm._motors] == [0.5] * 7
                if not h75:
                    expected = (
                        (-4.0, 8.0 / 65535),
                        (-4.0, 8.0 / 4095),
                        (-4.0, 8.0 / 4095),
                    )
                    assert all(m._packed_ranges == expected for m in arm._motors)
            assert not arm._can_dispatcher._recv_thread.is_alive()
            assert frames == (
                [(mid, handshake) for mid in range(first, first + 7)]
                + [
                    (mid, op)
                    for mid in range(first, first + 7)
                    for op in registers + optional
                ]
            )
        else:
            if case == "missing_axis":
                with pytest.raises(StateError, match=r"startup discovery.*6 responded"):
                    cls(side, channel, "virtual")
                assert frames == [
                    (mid, handshake) for mid in range(first, first + 7)
                ] + [(first + 6, handshake)]
            elif case == "invalid_enable":
                with pytest.raises(StateError, match="invalid enable state 9"):
                    cls(side, channel, "virtual")
                assert frames[-1] == (first, 0x2B)
            elif case == "invalidated":
                with pytest.raises(
                    StateError, match=rf"Motor {first} has incomplete startup feedback"
                ):
                    cls(side, channel, "virtual")
            else:
                with pytest.raises(TimeoutError):
                    cls(side, channel, "virtual")
                assert frames[-1] == (first, 0x1D)
            with ManagedCANDispatcher(channel, "virtual", model, side) as dispatcher:
                assert dispatcher._recv_thread.is_alive()
            assert not dispatcher._recv_thread.is_alive()


@pytest.mark.parametrize(
    "case",
    ["normal", "missing_wrist", "no_rest_reply", "no_fa_reply", "invalid_enable"],
)
def test_p7_native_startup_keeps_read_and_flash_phase_order(case, monkeypatch):
    pytest.importorskip("pinocchio")
    channel = "p7-startup-" + uuid.uuid4().hex
    frames = []
    legacy_send = VirtualBus.send

    def forbidden(*args, **kwargs):
        pytest.fail("The P7 constructor used a Python startup relay")

    monkeypatch.setattr(P7, "_check_motors", forbidden, raising=False)
    monkeypatch.setattr(A7Motor, "read_initial_state", forbidden)
    monkeypatch.setattr(MotorV2, "check_alive", forbidden)
    monkeypatch.setattr(MotorV2, "read_initial_state", forbidden)
    monkeypatch.setattr(MotorV2, "_probe_state_query", forbidden)

    with VirtualBus(channel=channel) as peer:

        def respond(bus, frame, *args, **kwargs):
            result = legacy_send(bus, frame, *args, **kwargs)
            if bus is peer:
                return result
            identifier, data = frame.arbitration_id, bytes(frame.data)
            assert not frame.is_extended_id
            if identifier in (0x600 + 56, 0x600 + 57):
                mid, op = identifier - 0x600, data[1]
                frames.append(("flash", mid, op))
                assert data[6] == 4, (
                    "The fixture is already configured and must receive no writes"
                )
                if case == "missing_wrist" and mid == 57:
                    return result
                value = (
                    bytes([2, 0, 0, 0])
                    if op == 0x0B
                    else struct.pack("<f", 0.3 if op % 2 == 0 else 0.01)
                )
                reply = bytes([mid, op]) + value + b"\x00\xff"
            elif identifier in (56, 57):
                assert data[:7] == b"\xff" * 7 and data[-1] in (0xFD, 0xFA)
                frames.append(("state", identifier, data[-1]))
                if (
                    case == "no_rest_reply"
                    and data[-1] == 0xFD
                    or case == "no_fa_reply"
                    and data[-1] == 0xFA
                ):
                    return result
                # Distinct angles prove that the Rest sample seeds the hold
                # target even though FA replaces measured telemetry.
                reply = bytes(
                    [0, 0x80 if data[-1] == 0xFD else 0x81, 0, 0x80, 0x08, 0, 0, 28]
                )
            else:
                assert 51 <= identifier <= 55 and len(data) == 1
                op = data[0]
                frames.append(("v1", identifier, op))
                value = 4 if op >= 0xA8 and op % 2 == 0 else -4 if op >= 0xA8 else 0.25
                reply = data + (
                    b"\x00" if op in (1, 0x2B) else struct.pack("<f", value)
                )
                if case == "invalid_enable" and op == 0x2B:
                    reply = data + b"\x09"
            legacy_send(
                peer,
                can.Message(
                    arbitration_id=identifier, data=reply, is_extended_id=False
                ),
            )
            return result

        monkeypatch.setattr(VirtualBus, "send", respond)
        if case == "normal":
            with P7(
                "right", channel, "virtual", apply_v2_current_loop_patch=True
            ) as arm:
                assert arm.get_angles()[:5] == [0.25] * 5
                for motor in arm._motors[5:]:
                    assert motor.temperature.temperature == 28
                    assert motor.control_angle.angle < motor.angle.angle
                assert arm.get_snapshot().angles == tuple(arm.get_angles())
            assert not arm._can_dispatcher._recv_thread.is_alive()
            before_scalar = (
                [("v1", mid, 1) for mid in range(51, 56)]
                + [("flash", mid, 0x0B) for mid in (56, 57)] * 2
                + [("flash", mid, op) for mid in (56, 57) for op in range(0x0C, 0x10)]
            )
            assert frames[: len(before_scalar)] == before_scalar
            assert frames[len(before_scalar)] == ("v1", 51, 0x06)
            assert frames[-4:] == [
                ("state", mid, op) for op in (0xFD, 0xFA) for mid in (56, 57)
            ]
        else:
            error, message = {
                "missing_wrist": (StateError, "57.*startup discovery.*6 responded"),
                "no_rest_reply": (TimeoutError, "56.*initial P7 feedback"),
                "no_fa_reply": (StateError, "56.*no complete FA feedback"),
                "invalid_enable": (StateError, "51.*invalid enable state 9"),
            }[case]
            with pytest.raises(error, match=message):
                P7("right", channel, "virtual", apply_v2_current_loop_patch=False)
            if case == "missing_wrist":
                assert frames[-2:] == [("flash", 57, 0x0B)] * 2
                assert len(frames) == 8
            elif case == "no_rest_reply":
                assert frames[-1] == ("state", 56, 0xFD)
            elif case == "invalid_enable":
                assert frames[-1] == ("v1", 51, 0x2B)
            else:
                assert frames[-1] == ("state", 56, 0xFA)
            with ManagedCANDispatcher(channel, "virtual", "p7", "right") as dispatcher:
                assert dispatcher._recv_thread.is_alive()
            assert not dispatcher._recv_thread.is_alive()
