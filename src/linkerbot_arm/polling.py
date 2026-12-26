"""Feedback rates for the SDK's background polling."""

from dataclasses import dataclass
from math import isfinite

from linkerbot_transport import _native

from linkerbot_arm.exceptions import ValidationError


@dataclass(frozen=True, slots=True)
class PollingPlan:
    """Requested rates in Hz; zero does not request that channel.

    A joint-state sample carries position, velocity and torque (current on
    H75). Separate channels reuse measurements carried by those replies when
    their rate suffices. Any other measurements in a reply still update the
    cache. Rates are scheduling targets, not guarantees of received samples.
    """

    joint_state_hz: float = 0.0
    current_hz: float = 0.0
    temperature_hz: float = 0.0

    def __post_init__(self) -> None:
        for name in ("joint_state_hz", "current_hz", "temperature_hz"):
            rate = getattr(self, name)
            try:
                valid = (
                    not isinstance(rate, bool)
                    and isinstance(rate, (int, float))
                    and isfinite(rate)
                    and rate >= 0
                    and (rate == 0 or isfinite(1.0 / rate))
                )
            except OverflowError:
                valid = False
            if not valid:
                raise ValidationError(f"{name} must be a finite non-negative rate")


def _feedback_plan(model, plan, key=None):
    """Build the full native plan before replacing any running work."""
    if not isinstance(plan, PollingPlan):
        raise TypeError("start_polling requires a PollingPlan")
    key = key or model.lower().replace(" ", "_")
    try:
        return _native.arm_feedback_plan(
            key, plan.joint_state_hz, plan.current_hz, plan.temperature_hz
        )
    except ValueError as error:
        # Preserve the SDK's field names and error precedence, even if the
        # plan requests both unsupported current and an excessive rate.
        if plan.current_hz:
            try:
                _native.arm_feedback_plan(key, 0, 1, 0)
            except ValueError:
                raise ValidationError(
                    f"{model} SDK does not support polling measured current"
                ) from error
        for name in ("joint_state_hz", "current_hz", "temperature_hz"):
            if getattr(plan, name) > 500:
                raise ValidationError(
                    f"{model}: {name} must not exceed 500 Hz"
                ) from error
        raise ValidationError(str(error)) from error


def _start_standard(arm, plan, sensors):
    """Apply a validated native plan through the existing motor hooks."""
    from linkerbot_arm._transport.targets import start_feedback_slots

    combined, registers, wrist, separate, watchdog = plan
    wrists = _native.arm_protocol.layout(arm._model_key)["watchdog_axes"]
    intervals = {sensors(op): period for op, period in registers}
    if arm._polling:
        arm.stop_polling()
    if not (combined or intervals or watchdog):
        return
    slots = None
    started = []
    try:
        if combined:
            slots = start_feedback_slots(
                arm._can_dispatcher,
                combined,
                arm._motors,
                layout="separate" if separate else "shared",
            )
        for index, motor in enumerate(arm._motors):
            if watchdog and index in wrists:
                started.append(motor)
                motor._start_planned_polling(wrist)
            elif combined or intervals:
                started.append(motor)
                if separate:
                    motor.start_polling(intervals, combined_interval_s=combined)
                else:
                    motor._start_polling(intervals, combined)
    except BaseException:
        if slots is not None:
            slots.close()
        for motor in started:
            motor.stop_polling()
        raise
    arm._polling = True


def _stop_standard(arm):
    from linkerbot_arm._transport.targets import stop_feedback_slots

    stop_feedback_slots(getattr(arm, "_can_dispatcher", None))
    for motor in arm._motors:
        motor.stop_polling()
    arm._polling = False
