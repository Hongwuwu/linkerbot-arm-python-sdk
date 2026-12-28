"""Arm wire primitives from the required native transport extension."""

import time

import can
from linkerbot_transport import _native
from linkerbot_transport.errors import ValidationError as TransportValidationError

from linkerbot_arm.exceptions import StateError, ValidationError

native = getattr(_native, "arm_protocol", None)
lifecycle = getattr(_native, "arm_lifecycle", None)
if not (
    all(
        hasattr(native, name)
        for name in (
            "layout",
            "channel",
            "models",
            "identify_raw",
            "h75_defaults",
            "mit_limits",
        )
    )
    and {
        "default_kp",
        "default_kd",
        "default_torque",
        "default_velocity",
        "default_acceleration",
        "heartbeat_s",
    }
    <= getattr(native, "p7", {}).keys()
    and all(
        hasattr(lifecycle, name)
        for name in ("maintain", "wait_status", "read_parameters", "confirm_stops")
    )
    and all(
        hasattr(_native, name)
        for name in ("ArmDevice", "ArmMotionClock", "ArmState", "A7LiteState")
    )
    and hasattr(_native, "socketcan_links")
    and hasattr(_native, "arm_write_motion_profile")
    and hasattr(getattr(_native, "ArmPath", None), "submit_owned")
    and all(
        hasattr(_native.ArmDevice, name)
        for name in (
            "read_lite_startup",
            "read_lite_register",
            "configure_lite_report_off",
            "read_p7_flash",
            "write_p7_flash",
            "read_scalar_startup",
            "read_scalar_diagnostic",
            "configure_lite_modes",
            "write_lite_stop",
            "write_lite_enable",
            "cancel_lifecycle_writes",
            "read_scalar_state",
            "begin_scalar_state",
            "finish_scalar_state",
            "enable_io_revision",
            "interrupt_enable_io",
            "begin_lite_status",
            "finish_lite_status",
            "write_h75_brake",
            "write_maintenance",
            "write_drive_enable",
            "write_scalar_mode",
            "write_lite_register",
            "begin_p7_status",
            "finish_p7_status",
            "write_lite_reporting",
            "write_h75_hold",
        )
    )
    and all(
        hasattr(_native.ArmMotionClock, name)
        for name in ("track_stream", "wait_released")
    )
):
    raise ImportError(
        "linkerbot-arm requires the full linkerbot-transport[can]>=2.1.0,<3 native SDK"
    )


def require_lite_codec() -> None:
    if len(getattr(native, "mit_axis_limits", ())) != 7 or not hasattr(
        native, "mit_axis"
    ):
        raise StateError(
            "A7 Lite requires the per-axis MIT codec (mit_axis_limits and mit_axis). "
            "Install the matching linkerbot-transport wheel for this linkerbot-arm build."
        )


def checked(encode, *args):
    try:
        return encode(*args)
    except TransportValidationError as error:
        raise ValidationError(*error.args) from error


command = native.command
write = native.write
read_float = native.read_float
unsigned_word = native.unsigned_word
read_integer = native.read_integer
lite_command = native.lite_command
lite_register = native.lite_register
p7_state = native.p7_state
p7_flash = native.p7_flash
Maintenance = lifecycle.Maintenance


def maintain(motor, drive, operation, checked_payload=None):
    """Keep each adapter's physical-send contract for native maintenance."""
    from .can import ManagedCANDispatcher
    from .targets import send_checked

    dispatcher = motor._dispatcher
    if isinstance(dispatcher, ManagedCANDispatcher) and dispatcher._write_maintenance(
        motor._id,
        drive,
        operation,
    ):
        return

    def send(identifier, extended, payload):
        if checked_payload is not None:
            checked_payload(payload)
        else:
            send_checked(
                motor._dispatcher,
                can.Message(
                    arbitration_id=identifier,
                    is_extended_id=extended,
                    data=payload,
                ),
            )

    lifecycle.maintain(drive, motor._id, operation, send, time.sleep)


def float_word(value):
    return checked(native.float_word, value)


def v1_write(op, value):
    return checked(native.v1_write, op, value)
