"""Drive transitions over the existing checked sends, locks and feedback relays."""

import logging

from linkerbot_transport import _native

from linkerbot_arm.arm.common import ControlMode
from linkerbot_arm.enable_state import _confirm_enable, _enable_sleep
from linkerbot_arm.exceptions import StateError

logger = logging.getLogger(__name__)
native = _native.arm_lifecycle


def transition(operation, *args):
    try:
        return operation(*args)
    except native.StateError as error:
        raise StateError(str(error)) from error


def _mode_reader(arm, wire, lite):
    def read(i):
        if lite:
            return arm._read_axis_run_mode(i, allow_timeout=True)
        mode = arm._read_axis_mode(i, allow_timeout=True)
        return int(wire[mode]) if mode is not None else None

    return read


def inspect_active(arm, enabled, wire, *, lite, faults=()):
    """Return confirmed axes for an active arm, None when enable is needed."""
    read = _mode_reader(arm, wire, lite)
    try:
        return native.inspect_active(lite, arm._motors[0]._id, enabled, faults, read)
    except native.StateError as error:
        if not lite:
            arm._control_mode = None
        raise StateError(str(error)) from error


def prepare_enable(arm, enabled, modes, wire, *, lite):
    """Only a confirmed stopped axis can have its mode changed."""
    desired = [int(wire[mode]) for mode in modes]
    read = _mode_reader(arm, wire, lite)

    def reset(i):
        arm._motors[i].reset_error()

    def write(i):
        return arm._write_axis_mode(i, modes[i], allow_timeout=True)

    return transition(
        native.prepare_enable,
        lite,
        arm._motors[0]._id,
        enabled,
        desired,
        read,
        reset,
        write,
    )


def enable_axes(motors, ready, enabled=None, *, attempted=None, h75=False):
    # A7/P7 send all requests before the settling delay. No target lock may
    # be held during confirmation: healthy wrists still need their heartbeat.
    delay = _enable_sleep if enabled is None else None
    if enabled is None:
        enabled = [False] * len(motors)

    def request(i):
        if attempted is not None:
            attempted.append(i)
        if h75:
            motors[i]._request_enable()
        else:
            motors[i].enable()

    def confirm(i):
        return _confirm_enable(motors[i])

    return native.enable(list(ready), enabled, request, confirm, delay)


def disable_motors(motors, indices=None, *, confirm=False):
    errors = []

    def stop(i):
        motor = motors[i]
        try:
            motor.disable()
            return True
        except BaseException as error:
            if not confirm and not isinstance(error, Exception):
                raise
            errors.append((motor, error))
            logger.error("Motor %d disable failed: %s", motor._id, error)
            return False

    sent = native.disable(
        list(range(len(motors)) if indices is None else indices), None, stop
    )
    if confirm:
        # Lite rollback and explicit recovery only. Ordinary disable has
        # never requested feedback or changed the active-report setting.
        from linkerbot_arm.arm.a7_lite.motor import (
            A7liteMotor,
            _begin_drive_query,
            _check_drive_query,
        )

        reads = {}

        def request(i):
            motor = motors[i]
            try:
                if (
                    getattr(motor._confirm_drive_state, "__func__", None)
                    is not A7liteMotor._confirm_drive_state
                    or getattr(motor._query_drive_state, "__func__", None)
                    is not A7liteMotor._query_drive_state
                ):
                    motor._confirm_drive_state(False)
                    return False
                reads[i] = _begin_drive_query(motor)
                return True
            except BaseException as error:
                errors.append((motors[i], error))
                return False

        def check(i, timeout, last):
            try:
                return _check_drive_query(
                    motors[i], reads[i], timeout, False, False, last
                )
            except BaseException as error:
                errors.append((motors[i], error))
                return True

        native.confirm_stops(sent, True, request, check)
    return errors


def enable_position(arm, reset_stream=None):
    """A7/P7 adapter: release the hold lock before native group confirmation."""
    with arm._holding_targets():
        if reset_stream is not None:
            reset_stream()
        arm.reset_error()
        arm.set_control_mode(arm._control_mode or ControlMode.PP)
    candidates = range(len(arm._motors))
    if arm._motion_timer._halted:
        candidates = arm._seed_enable_positions(candidates)
    enable_axes(arm._motors, candidates)


def disable_position(arm, reset_stream=None):
    with arm._software_stop(disable=True):
        if reset_stream is not None:
            reset_stream()
        errors = disable_motors(arm._motors)
        if errors:
            raise errors[0][1]
