"""Drive transitions over the existing checked sends, locks and feedback relays."""

import logging

from linkerbot_transport import _native

from linkerbot_arm.arm.common import ControlMode
from linkerbot_arm.enable_state import (
    _check_enable,
    _confirm_enable,
    _enable_sleep,
    _EnableInterrupted,
)
from linkerbot_arm.exceptions import (
    StateError,
    ValidationError,
    _EnableRollbackUnconfirmed,
)

logger = logging.getLogger(__name__)
native = _native.arm_lifecycle


def transition(operation, *args):
    try:
        return operation(*args)
    except native.StateError as error:
        raise StateError(str(error)) from error


def _wire_mode(arm, wire, i, mode):
    # A7/P7 share the PP API but not the wrist's P-T-M register value.
    table = wire if wire is not None else arm._motors[i]._position_modes
    try:
        return int(table[mode])
    except (KeyError, TypeError) as error:
        raise ValidationError("Unsupported arm control mode") from error


def _mode_reader(arm, wire, lite, *, allow_timeout=True):
    def read(i):
        if lite:
            return arm._read_axis_run_mode(i, allow_timeout=allow_timeout)
        mode = arm._read_axis_mode(i, allow_timeout=allow_timeout)
        return _wire_mode(arm, wire, i, mode) if mode is not None else None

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


def prepare_enable(arm, enabled, modes, wire, *, lite, enabling=True):
    """Only a confirmed stopped axis can have its mode changed."""
    desired = [_wire_mode(arm, wire, i, mode) for i, mode in enumerate(modes)]
    read = _mode_reader(arm, wire, lite, allow_timeout=enabling)

    def reset(i):
        if enabling:
            arm._motors[i].reset_error()

    def write(i):
        return arm._write_axis_mode(i, modes[i], allow_timeout=enabling)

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


def enable_axes(motors, ready, enabled, *, attempted=None, h75=False, grouped=False):
    # A7/P7 send all requests before the settling delay. No target lock may
    # be held during confirmation: healthy wrists still need their heartbeat.
    delay = (
        _enable_sleep
        if grouped and any(enabled[i] is not True for i in ready)
        else None
    )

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
    if getattr(arm, "_enable_rollback_pending", False):
        raise _EnableRollbackUnconfirmed("Call disable before retrying enable")
    entry = arm.get_enable_state(timeout=0.1).joints
    enabled = [joint.enabled for joint in entry]
    with arm._holding_targets():
        if reset_stream is not None:
            reset_stream()
    candidates = arm._configure_position_drives(
        arm._control_mode or ControlMode.PP, enabled=enabled
    )
    for i in candidates:
        # The native enable skips live drives. Adopt their measured status
        # without issuing a second command or using a stale target.
        motor = arm._motors[i]
        sample = motor._enable_feedback
        if enabled[i] is True and sample is not None and sample.enabled is True:
            motor._enabled = True
            motor._enable_pending = False
    if arm._motion_timer._halted:
        candidates = arm._seed_enable_positions(candidates)
    attempted = []
    try:
        enable_axes(arm._motors, candidates, enabled, attempted=attempted, grouped=True)
    except _EnableInterrupted:
        raise  # The concurrent stop owns all subsequent writes.
    except BaseException as error:
        _check_enable()
        rollback = [i for i in attempted if entry[i].enabled is False]
        failures = disable_motors(arm._motors, rollback)
        _check_enable()
        observed = arm.get_enable_state(timeout=0.1).joints
        uncertain = [
            entry[i].motor_id
            for i in attempted
            if entry[i].enabled is not True and observed[i].enabled is not False
        ]
        if failures or uncertain:
            arm._enable_rollback_pending = True
            arm._pause_motion_targets()
            if isinstance(error, Exception):
                failed = sorted(set(uncertain) | {m._id for m, _ in failures})
                raise _EnableRollbackUnconfirmed(
                    f"Enable failed: {error}; rollback unconfirmed for motors {failed}"
                ) from error
        raise


def calibrate_position(arm):
    """Reserve the same transition as enable, including the first status read."""
    with arm._enable_scope():
        if arm.is_moving() or arm.get_enable_state(timeout=0.1).state != "disabled":
            raise StateError("Calibration requires an idle arm and all drives disabled")
        _check_enable()
        arm.reset_error()
        for i, motor in enumerate(arm._motors):
            _check_enable()
            try:
                motor.calibrate_zero()
            except Exception:
                logger.error("Calibration stopped at J%d (motor %d)", i + 1, motor._id)
                raise


def disable_position(arm, reset_stream=None):
    with arm._software_stop(disable=True):
        if reset_stream is not None:
            reset_stream()
        errors = disable_motors(arm._motors)
        if errors:
            raise errors[0][1]
        if getattr(arm, "_enable_rollback_pending", False):
            if arm.get_enable_state(timeout=0.1).state != "disabled":
                raise _EnableRollbackUnconfirmed("Drive disable remains unconfirmed")
            arm._enable_rollback_pending = False
