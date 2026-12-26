"""Offline motor-driver contracts with and without the optional Arm codecs."""

import math

import can
import pytest

from linkerbot_arm import TimeoutError, ValidationError
from linkerbot_arm._transport import protocol
from linkerbot_arm.arm.a7.motor import A7Motor
from linkerbot_arm.arm.a7_lite.motor import A7liteMotor
from linkerbot_arm.arm.h75.motor import H75Motor
from linkerbot_arm.arm.p7.motor_v2 import MotorV2
from tests.test_transport_frames import FakeDispatcher


@pytest.mark.parametrize(
    "driver,mid,identifier,command_hex,reply,read,expected",
    [
        (A7Motor, 61, 61, "01", "0101215601", "read_version", "1.33"),
        (
            MotorV2,
            66,
            0x642,
            "670a000000000476",
            "420a250326ef00ff",
            "read_version",
            "0xEF260325",
        ),
        (
            H75Motor,
            61,
            61,
            "02",
            "02a1b2c3d4e5f6",
            "read_serial_number",
            "A1B2C3D4E5F6",
        ),
        (
            A7liteMotor,
            61,
            0x11003DFD,
            "0310000000000000",
            "0310000001020304",
            "read_version",
            "1.2.3.4",
        ),
    ],
)
@pytest.mark.parametrize("right", [False, True])
@pytest.mark.parametrize("invalid", [{"is_rx": False}, {"bitrate_switch": True}])
def test_echo_or_invalid_classic_reply_cannot_complete_diagnostic_read(
    driver, mid, identifier, command_hex, reply, read, expected, invalid, right
):
    bus = FakeDispatcher()
    reply = bytes.fromhex(reply)
    if right:
        mid -= 10
        identifier -= (10 << 8) if driver is A7liteMotor else 10
        if driver is MotorV2:
            reply = bytes([mid]) + reply[1:]
    motor = driver(mid, bus)
    response = can.Message(
        arbitration_id=identifier,
        is_extended_id=driver is A7liteMotor,
        data=reply,
        **invalid,
    )
    request_id = (
        0x1100FD00 + mid
        if driver is A7liteMotor
        else 0x600 + mid
        if driver is MotorV2
        else mid
    )

    def respond(frame):
        assert frame.arbitration_id == request_id
        assert frame.is_extended_id == (driver is A7liteMotor)
        assert bytes(frame.data) == bytes.fromhex(command_hex)
        bus.feedback(response)

    bus.send = respond
    with pytest.raises(TimeoutError):
        getattr(motor, read)(timeout_s=0)
    response.is_rx = True
    response.bitrate_switch = False
    result = getattr(motor, read)(timeout_s=0)
    assert (
        result if isinstance(result, str) else result["firmware_version"]
    ) == expected


def test_h75_per_motor_units_and_negative_combined_position():
    bus = FakeDispatcher()
    motors = [
        H75Motor(61, bus, gear_ratio=50, rpm_full_scale=3000, current_full_scale_a=22),
        H75Motor(62, bus, gear_ratio=100, rpm_full_scale=3000, current_full_scale_a=44),
    ]
    for motor in motors:
        motor._combined_active = True
        bus.feedback(
            can.Message(
                arbitration_id=motor._id,
                is_extended_id=False,
                data=bytes.fromhex("94ff0000e0004000"),
            )
        )
    assert [m.angle.angle for m in motors] == pytest.approx(
        [-math.pi / 25, -math.pi / 50]
    )
    assert [m.velocity.velocity for m in motors] == pytest.approx(
        [-math.pi, -math.pi / 2]
    )
    assert [m.current.current for m in motors] == [22, 44]
    for motor in motors:
        motor.set_angle(motor.angle.angle)
    assert [bytes(msg.data) for msg in bus.sent] == [bytes.fromhex("0aff000000")] * 2


@pytest.mark.skipif(protocol.native is None, reason="requires linkerbot-arm-cpp codecs")
@pytest.mark.parametrize("driver", [A7Motor, MotorV2, A7liteMotor, H75Motor])
def test_invalid_native_target_does_not_change_the_last_accepted_setpoint(driver):
    bus = FakeDispatcher()
    motor = driver(66, bus)
    motor.set_angle(0.25)
    with pytest.raises(ValidationError):
        motor.set_angle(float("nan"))
    assert len(bus.sent) == 1
    assert motor.control_angle.angle == 0.25
