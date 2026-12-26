"""Validate a whole Cartesian line and retime it with one shared time scale."""

import math
import warnings

from linkerbot_arm.arm.common import _native_planning as native
from linkerbot_arm.arm.common._motion import validate_target
from linkerbot_arm.arm.common._stream import WAYPOINT_INTERVAL, plan_linear
from linkerbot_arm.exceptions import ValidationError


class LinearPlanningError(ValidationError):
    """Rejected before any position target or drive parameter is written."""


def check_line_rates(
    velocity, angular_velocity, acceleration, angular_acceleration, *, strict=False
):
    """Preserve H75's stricter public type contract while sharing MoveL bounds."""
    values = (velocity, angular_velocity, acceleration, angular_acceleration)
    if strict:
        values = tuple(
            v if isinstance(v, (int, float)) and not isinstance(v, bool) else math.nan
            for v in values
        )
    i = native.invalid_line_rate(*values)
    if i is not None:
        name = (
            "max_velocity",
            "max_angular_velocity",
            "acceleration",
            "angular_acceleration",
        )[i]
        maximum = native.line_maxima[i]
        if strict:
            raise ValidationError(f"{name} must be finite and in (0, {maximum}]")
        raise ValidationError(f"{name} {values[i]} out of range (0, {maximum}]")


def line_start(arm, angles, pose, *, validate=False):
    """Read once unless supplied, then compare the supplied pose with FK."""
    if angles is None:
        if pose is not None:
            raise ValueError(
                "current_angles must be provided when current_pose is specified."
            )
        angles = arm.get_angles()
    if validate:
        validate_target(arm, angles)
    actual = arm._kx.forward_kinematics(angles)
    if pose is not None:
        if arm._poses_close(actual, pose):
            return angles, pose
        warnings.warn(
            "current_pose does not match FK(current_angles). Using FK result instead.",
            stacklevel=3,
        )
    return angles, actual


def plan_bounded_linear(
    arm, current_pose, current_angles, target_pose, *, profiles, **requested
):
    """Retime the line against supplied joint bounds, skipping unused ramps."""

    def sample(speed, acceleration, angular_speed, angular_acceleration, tolerance):
        return plan_linear(
            arm,
            current_pose,
            current_angles,
            target_pose,
            max_velocity=speed,
            acceleration=acceleration,
            max_angular_velocity=angular_speed,
            angular_acceleration=angular_acceleration,
            ik_tolerance=tolerance,
        )

    rates = (
        requested["max_velocity"],
        requested["acceleration"],
        requested["max_angular_velocity"],
        requested["angular_acceleration"],
    )
    limits = (
        [row if row is not None else [] for row in profiles]
        if profiles
        else [[], [], []]
    )
    kx = arm._kx
    batch = hasattr(type(kx), "_can_batch_line") and kx._can_batch_line()
    if batch:
        from ._motion import _check_target_shape

        _check_target_shape(arm, current_angles)
        if current_pose == target_pose:
            validate_target(arm, current_angles)
    try:
        points, summary = native.linear_plan(
            current_angles,
            current_pose.to_list(),
            target_pose.to_list(),
            rates,
            limits,
            WAYPOINT_INTERVAL,
            None if batch else sample,
            arm._motion_timer._planner_cancel(),
            kx._native_kinematics if batch else None,
            kx.get_joint_limits() if batch else [],
            kx._line_fallback if batch and not kx._builtin else None,
            native=True,
        )
    except ValueError as error:
        raise LinearPlanningError(str(error)) from error
    if summary is not None:
        summary["joint_limits_applied"] = profiles is not None
    return points, summary
