"""Read-only startup discovery shared by all arm models and CAN backends."""

from linkerbot_arm._transport.protocol import lifecycle
from linkerbot_arm.arm.common._diagnostics import describe_motor
from linkerbot_arm.exceptions import StateError

# Startup-only budgets. Motor.check_alive() keeps its public defaults.
_TOTAL_TIMEOUT = lifecycle.startup_timeout_s


def initialize_scalar(arm, prepare_p7_wrists=None):
    """Project standard native startup replies into the existing motor API."""
    dispatcher = arm._can_dispatcher
    missing, parameters, elapsed, feedback, ranges = dispatcher._read_scalar_startup(
        prepare_p7_wrists
    )
    raise_missing_motors(arm._motors, missing, elapsed)
    for motor, state, sample, axis_ranges in zip(
        arm._motors, parameters, feedback, ranges
    ):
        motor._apply_scalar_startup(state, sample, axis_ranges)
    dispatcher._start_receiver()


def raise_missing_motors(motors, pending, elapsed_s):
    if pending:
        names = ", ".join(describe_motor(motors[i]._id) for i, _ in pending)
        counts = ", ".join(f"{motors[i]._id}={attempts}" for i, attempts in pending)
        raise StateError(
            f"{names} did not respond during startup discovery. "
            f"Expected {len(motors)} joints, {len(motors) - len(pending)} responded. "
            f"Attempts by CAN ID: {counts}; per-attempt budgets 100/200 ms, "
            f"total budget {_TOTAL_TIMEOUT:.1f}s, elapsed {elapsed_s:.3f}s. "
            "Check CAN communication, wiring, and power."
        )
