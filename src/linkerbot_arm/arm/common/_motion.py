"""Shared validation and timing for arm motion commands."""

import math
import time

import can

from linkerbot_arm._transport.protocol import checked
from linkerbot_arm._transport.targets import PreparedTarget
from linkerbot_arm.arm.common import ControlMode
from linkerbot_arm.arm.common import _native_planning as native
from linkerbot_arm.arm.common.model import AngleState, Pose
from linkerbot_arm.exceptions import StateError


def poses_close(a: Pose, b: Pose, pos_tol: float = 1e-3, rot_tol: float = 1e-2) -> bool:
    """Check translation (metres) and shortest orientation change (radians)."""
    return native.poses_close(a.to_list(), b.to_list(), pos_tol, rot_tol)


def _check_target_shape(arm, angles):
    modes = getattr(arm, "_control_modes", None)
    if modes is not None and ControlMode.MIT in modes:
        raise StateError(
            "Register angle command is unavailable while any joint is in "
            "MIT mode; use set_mits() or stream_joint_targets()"
        )
    if len(angles) != len(arm._motors):
        raise ValueError(f"Angles count must be {len(arm._motors)}, got {len(angles)}")


def validate_target(arm, angles, *, check_limits=True):
    """Validate and return any checked limits without submitting the target."""
    _check_target_shape(arm, angles)
    limits = arm._kx.get_joint_limits() if check_limits else None
    if check_limits and (limits is None or len(limits) != len(angles)):
        raise StateError("Joint limit count must match the joint count")
    checked(native.validate_target, angles, limits)
    return limits


def position_targets(arm, angles, *, check_limits=True):
    """Encode a complete validated batch once, before touching admission state."""
    motors = arm._motors
    state = getattr(motors[0], "_standard_state", None)
    extended = state is None
    if extended:
        state = getattr(motors[0], "_lite_state", None)
    if state is None:
        validate_target(arm, angles, check_limits=check_limits)
        return tuple(m._prepare_angle(a) for m, a in zip(motors, angles))
    _check_target_shape(arm, angles)
    limits = arm._kx.get_joint_limits() if check_limits else None
    if check_limits and (limits is None or len(limits) != len(angles)):
        raise StateError("Joint limit count must match the joint count")
    try:
        frames = checked(state.encode_positions, angles, limits)
    except TypeError:
        # Retain the SDK's indexed diagnostics on malformed native inputs.
        validate_target(arm, angles, check_limits=check_limits)
        raise
    return prepared_batch(motors, angles, frames, extended=extended)


def prepared_batch(motors, angles, frames, *, extended, mit=None):
    """Keep public command caches synchronized with admission of a native batch."""
    stamp = time.time()
    targets = []
    for i, (motor, angle, (identifier, data)) in enumerate(
        zip(motors, angles, frames, strict=True)
    ):
        if (identifier & 255 if extended else identifier) != motor._id:
            raise StateError("Native arm batch does not match configured motor order")
        updates = {"_control_angle": AngleState(angle=angle, timestamp=stamp)}
        if mit is not None and mit[i] is not None:
            velocity, kp, kd, _ = mit[i]
            updates.update(_mit_velocity=velocity, _mit_kp=kp, _mit_kd=kd)
        targets.append(
            PreparedTarget(
                motor,
                can.Message(
                    arbitration_id=identifier, is_extended_id=extended, data=data
                ),
                updates,
            )
        )
    return tuple(targets)


def _rate(value):
    # Preserve the scalar API's type checks. C++ ignores rates on stationary axes.
    return (
        value
        if isinstance(value, (int, float)) and not isinstance(value, bool)
        else math.nan
    )


def trapezoidal_duration(distance, speed, acceleration):
    try:
        return native.trapezoid_duration(distance, _rate(speed), _rate(acceleration))
    except ValueError as error:
        raise StateError(str(error)) from error


def joint_duration(current, target, speeds, accelerations):
    try:
        return native.joint_duration(
            current,
            target,
            [_rate(v) for v in speeds],
            [_rate(a) for a in accelerations],
        )
    except ValueError as error:
        raise StateError(str(error)) from error


def point_duration(arm, target):
    try:
        return arm._move_duration(
            arm.get_angles(),
            target,
            arm.get_control_velocities(),
            arm.get_control_acceleration(),
        )
    except AttributeError as error:
        raise StateError(
            "Motion feedback or control parameters are unavailable; "
            "read initial state and set_velocities()/set_accelerations() before moving"
        ) from error


def _point_target_interval(
    previous, target, velocities, speeds, accelerations, elapsed, *, decelerations=None
):
    """Find a shared interval that keeps an unchanged joint waypoint admissible.

    For a displacement d and previous signed velocity v, the next sample has
    velocity d / dt. Both the speed and signed velocity change must fit the
    profile. Optional independent braking preserves the symmetric default.
    Deceleration can exclude an interval between two roots; after a scheduling
    stall, wait past that interval rather than dropping or changing the point.
    """
    braking = accelerations if decelerations is None else decelerations
    try:
        return native.point_interval(
            previous, target, velocities, speeds, accelerations, braking, elapsed
        )
    except ValueError as error:
        raise StateError(str(error)) from error
