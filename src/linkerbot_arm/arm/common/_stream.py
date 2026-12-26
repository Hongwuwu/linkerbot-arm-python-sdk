"""Ordered host trajectories with no catch-up bursts after planning or stalls."""

import logging
import math
import time
from itertools import islice

from linkerbot_transport import SendOutcome

from linkerbot_arm._transport.protocol import checked
from linkerbot_arm._transport.targets import TargetQueueMixin
from linkerbot_arm.arm.common import _native_planning as native
from linkerbot_arm.arm.common._motion import (
    _check_target_shape,
    _point_target_interval,
    position_targets,
    validate_target,
)
from linkerbot_arm.arm.common.model import AccelerationState, VelocityState
from linkerbot_arm.enable_state import _active_enable, _check_enable
from linkerbot_arm.exceptions import CANError, StateError

logger = logging.getLogger(__name__)
WAYPOINT_INTERVAL = 0.01
_WINDOW = 64


def write_owned_profile(arm, values, *, velocity, motor_types):
    """Use the shared native writer for the SDK worker's temporary settings."""
    from linkerbot_arm._transport.can import ManagedCANDispatcher

    dispatcher = getattr(arm, "_can_dispatcher", None)
    if (
        not isinstance(dispatcher, ManagedCANDispatcher)
        or not arm._motion_timer._is_worker_thread()
        or _active_enable.get() is not None
    ):
        return False
    motors = arm._motors
    indices = dispatcher._axis_indices
    if len(motors) != len(indices):
        return False
    methods = (
        ("set_velocity",) if velocity else ("set_acceleration", "set_deceleration")
    )
    for axis, motor in enumerate(motors):
        if type(motor) not in motor_types or motor._dispatcher is not dispatcher:
            return False
        if indices.get(motor._id, indices.get(motor._id << 8)) != axis:
            return False
        if any(name in vars(motor) for name in methods):
            return False

    values = tuple(values)

    def publish(axis):
        stamp = time.time()
        if velocity:
            motors[axis]._control_velocity = VelocityState(
                velocity=values[axis],
                timestamp=stamp,
            )
        else:
            motors[axis]._control_acceleration = AccelerationState(
                acceleration=values[axis],
                timestamp=stamp,
            )

    dispatcher._write_lifecycle(
        native.write_motion_profile, dispatcher._device, values, velocity, publish
    )
    return True


class _JointSamples:
    """Lazy monotone joint profile, bounded by its two endpoints."""

    def __init__(self, samples, count, start, goal, path=None):
        self.path = path
        self.samples = samples
        self.count = count
        self.bounds = (tuple(start), tuple(goal))

    def __iter__(self):
        return self

    def __next__(self):
        return next(self.samples)


class _TargetDelay(Exception):
    """Retry the same owned waypoint after a cancellable profile delay."""

    def __init__(self, seconds):
        self.seconds = seconds


def plan_linear(arm, current_pose, current_angles, target_pose, **kwargs):
    """Finish and validate the whole plan before modifying drive parameters."""
    kx = arm._kx
    # Do not import the optional Pinocchio stack for custom planners.
    if hasattr(type(kx), "_can_batch_line") and kx._can_batch_line():
        line = kx._make_line(
            current_pose, target_pose, waypoint_interval=WAYPOINT_INTERVAL, **kwargs
        )
        _check_target_shape(arm, current_angles)
        if line.duration == 0:
            validate_target(arm, current_angles)
        return checked(
            line.sample_joints,
            kx._native_kinematics,
            current_angles,
            kx.get_joint_limits(),
            kwargs.get("ik_tolerance", 1e-4),
            arm._motion_timer._planner_cancel(),
            None if kx._builtin else kx._line_fallback,
            True,  # Keep the solved points in the native plan.
        )

    waypoints = []
    for waypoint in kx.plan_move_l(
        current_pose,
        current_angles,
        target_pose,
        waypoint_interval=WAYPOINT_INTERVAL,
        **kwargs,
    ):
        if arm._motion_timer._wait_cancelled(0):
            return []
        angles = list(waypoint.angles)
        validate_target(arm, angles)
        waypoints.append(angles)
    return waypoints


def _profile_bounds(maximum, count):
    values = [maximum] * count if isinstance(maximum, (int, float)) else list(maximum)
    if len(values) != count or any(not math.isfinite(v) or v <= 0 for v in values):
        raise StateError("Invalid per-joint streaming profile bounds")
    return values


def _read_limits(
    arm,
    max_velocity,
    max_acceleration,
    *,
    min_acceleration=1.0,
    independent_deceleration=False,
):
    try:
        velocities = arm.get_control_velocities()
        accelerations = arm.get_control_acceleration()
        decelerations = (
            arm.get_control_decelerations() if independent_deceleration else None
        )
    except AttributeError as error:
        raise StateError(
            "Control limits unavailable; read or set them before motion"
        ) from error
    fields = [
        ("velocity", velocities, 0, max_velocity),
        ("acceleration", accelerations, min_acceleration, max_acceleration),
    ]
    if decelerations is not None:
        fields.append(
            ("deceleration", decelerations, min_acceleration, max_acceleration)
        )
    for name, values, minimum, maxima in fields:
        if not all(
            isinstance(v, (int, float)) for v in values
        ) or not native.valid_profile(values, maxima, minimum):
            raise StateError(
                f"Cannot restore invalid control {name}; set valid limits before motion"
            )
    return (
        list(velocities),
        list(accelerations),
        None if decelerations is None else list(decelerations),
    )


def wait_target_delivery(arm):
    """Wait outside the motion lock for the last built-in target batch.

    Custom dispatchers retain their synchronous send contract. Cancellation
    stops this wait but cannot retract frames already handed to the backend.
    """
    dispatcher = getattr(arm, "_can_dispatcher", None)
    timer = arm._motion_timer
    if isinstance(dispatcher, TargetQueueMixin):
        with dispatcher._target_lock:
            receipt = dispatcher._last_target_receipt
        if receipt is not None:
            if dispatcher._arm_cycle is not None:
                if not timer._wait_receipt(receipt):
                    return False
            else:
                # A synchronous custom dispatcher can drive its own clock.
                while not receipt.done():
                    if timer._wait_cancelled(0.001):
                        return False
            if timer._wait_cancelled(0):
                return False
            try:
                result = receipt.result()
            except Exception as error:
                raise CANError(f"Position target delivery failed: {error}") from error
            if result.outcome is not SendOutcome.DISPATCHED:
                raise CANError(f"Position target was not dispatched: {result.outcome}")
    return not timer._wait_cancelled(0)


def _native_positions(
    arm, cycle, waypoints, *, check_limits, settle, profile, before_first_target
):
    """Submit one immutable native path, or windows for a custom sampler."""
    timer = arm._motion_timer

    def encode(point):
        angles = list(point)
        return angles, position_targets(arm, angles, check_limits=check_limits)

    if isinstance(waypoints, _JointSamples):
        count = waypoints.count
        # Each joint interpolates monotonically between these extrema. Check
        # register representability before the first send, even for a long move.
        preflight = waypoints.bounds
    else:
        count = len(waypoints)
        # Cartesian paths can reverse; validate the whole path before admission.
        preflight = waypoints
    if not count:
        return
    first = arm._motors[0]
    state = getattr(first, "_standard_state", None) or getattr(
        first, "_lite_state", None
    )
    source = waypoints.path if isinstance(waypoints, _JointSamples) else waypoints
    path = None
    if state is not None and source is not None:
        _check_target_shape(arm, preflight[0])
        limits = arm._kx.get_joint_limits() if check_limits else None
        if check_limits and (limits is None or len(limits) != len(arm._motors)):
            raise StateError("Joint limit count must match the joint count")
        try:
            path = checked(
                native.arm_path,
                state,
                source,
                [motor._id for motor in arm._motors],
                limits,
            )
            if not checked(path.preflight, timer._planner_cancel()):
                return
        except TypeError:
            # Preserve indexed SDK diagnostics without a Python pass in the common case.
            for point in preflight:
                validate_target(arm, point, check_limits=check_limits)
            raise
    elif count > _WINDOW:
        for point in preflight:
            if timer._wait_cancelled(0):
                return
            encode(point)

    samples = iter(waypoints)

    def window():
        positions, frames = [], []
        for point in islice(samples, _WINDOW):
            if timer._wait_cancelled(0):
                break
            angles, row = encode(point)
            positions.append(angles)
            frames.append(row)
        return positions, frames

    admitted = count
    if path is None:
        positions, frames = window()
        admitted = len(frames)
    if profile is None and getattr(arm, "_point_target_profile", None) is not None:
        speeds, ramps = arm._point_target_profile
        profile = (arm._stream_target_state[0], speeds, ramps, ramps)
    guard = getattr(arm, "_require_point_mode", arm._require_joints_ready)

    def check_state():
        _check_enable()
        guard()

    receipt = None
    try:
        with timer._lock:
            if timer._wait_cancelled(0):
                return
            _check_enable()
            timer._require_admission()
            guard()
            if before_first_target is not None:
                before_first_target()
                if timer._wait_cancelled(0):
                    return
                timer._require_admission()
                check_state()
            if path is not None:
                receipt = cycle.submit_path(
                    path, arm._motors, WAYPOINT_INTERVAL, profile or [], timer._event
                )
                if receipt is None:
                    return
            else:
                receipt = cycle.submit_stream(
                    frames,
                    WAYPOINT_INTERVAL,
                    positions,
                    profile or [],
                    total=count,
                )
                # A custom sampler publishes more windows through Python.
                timer._event.track_stream(cycle.dispatcher._device, id(receipt))
            if profile is None and hasattr(arm, "_reset_stream_target"):
                # P7 must seed the next external target from measured angles.
                arm._reset_stream_target()

        # Only a custom sampler requires window refill. The native cycle
        # observes drive faults at RX and cancels before any subsequent claim.
        while admitted < count and not receipt.done():
            if timer._wait_cancelled(WAYPOINT_INTERVAL):
                return
            check_state()
            completed = receipt.sent_frames // len(arm._motors)
            if admitted - completed <= _WINDOW:
                positions, frames = window()
                if timer._wait_cancelled(0):
                    return
                if not frames:
                    raise StateError("Trajectory ended before its last waypoint")
                cycle.extend_stream(
                    receipt,
                    admitted,
                    frames,
                    positions,
                    admitted + len(frames) == count,
                )
                admitted += len(frames)
        if not timer._wait_receipt(receipt, check_state):
            return
        try:
            result = receipt.result()
        except Exception as error:
            raise CANError(f"Position target delivery failed: {error}") from error
        if result.outcome is not SendOutcome.DISPATCHED:
            raise CANError(f"Position target was not dispatched: {result.outcome}")
    finally:
        if receipt is not None:
            timer._event.clear_stream(id(receipt))
            if not receipt.done():
                # Also drain on failure, including after submission but before
                # the supervisor started waiting.
                cycle.cancel_stream(receipt)
    if settle:
        timer._wait_cancelled(max(WAYPOINT_INTERVAL, cycle.last_rest_s))


def stream_positions(
    arm,
    waypoints,
    *,
    check_limits=True,
    settle=True,
    joint_profile=None,
    wait_for_delivery=False,
    before_first_target=None,
):
    """Send owned position targets without reading or writing drive profiles.

    The caller reserves MotionTimer._stream_scope. Pacing and cancellation
    match profile-backed streaming. Optional joint limits defer an unchanged
    waypoint using actual admission intervals. Delivery pacing prevents the
    built-in CAN FIFO from accumulating and later bursting a point trajectory.
    The optional first-target check runs at admission, after any pacing delay.
    """
    timer = arm._motion_timer
    if wait_for_delivery and not wait_target_delivery(arm):
        return
    dispatcher = getattr(arm, "_can_dispatcher", None)
    if isinstance(dispatcher, TargetQueueMixin):
        cycle = getattr(dispatcher, "_arm_cycle", None)
        if cycle is not None and isinstance(
            waypoints, (_JointSamples, list, tuple, native.linear_samples)
        ):
            return _native_positions(
                arm,
                cycle,
                waypoints,
                check_limits=check_limits,
                settle=settle,
                profile=joint_profile,
                before_first_target=before_first_target,
            )
    if joint_profile is not None:
        position, speeds, accelerations, decelerations = joint_profile
        position = list(position)
        velocity = [0.0] * len(position)
        admitted_at = time.perf_counter()

    first_target = True

    def submit(angles):
        nonlocal position, velocity, admitted_at, first_target
        if joint_profile is not None:
            now = time.perf_counter()
            elapsed = max(0.0, now - admitted_at)
            interval = _point_target_interval(
                position,
                angles,
                velocity,
                speeds,
                accelerations,
                elapsed,
                decelerations=decelerations,
            )
            if not math.isfinite(interval):
                raise StateError("Point target interval must be finite")
            if elapsed == 0 or interval > elapsed:
                raise _TargetDelay(max(interval - elapsed, math.ulp(now)))
        if first_target and before_first_target is not None:
            before_first_target()
        arm._set_angles(angles, check_limits=check_limits)
        first_target = False
        if joint_profile is not None:
            # Use the same submission timestamp that passed admission. A custom
            # synchronous sender may spend time returning after acceptance.
            velocity = [
                (goal - start) / (now - admitted_at)
                for start, goal in zip(position, angles)
            ]
            position, admitted_at = list(angles), now

    for angles in waypoints:
        deadline = time.perf_counter() + WAYPOINT_INTERVAL
        while True:
            if timer._wait_cancelled(max(0.0, deadline - time.perf_counter())):
                return
            if time.perf_counter() >= deadline:
                break
        while True:
            try:
                if not timer._run_unless_cancelled(lambda: submit(angles)):
                    return
                break
            except _TargetDelay as deferred:
                # Admission releases the motion lock before waiting, so
                # stop/disable can still cancel a delayed point immediately.
                if timer._wait_cancelled(deferred.seconds):
                    return
        if wait_for_delivery and not wait_target_delivery(arm):
            return
    if settle:
        rest = WAYPOINT_INTERVAL
        if joint_profile is not None:
            rest = max(rest, *(abs(v) / d for v, d in zip(velocity, decelerations)))
        timer._wait_cancelled(rest)


def stream_targets(
    arm,
    waypoints,
    *,
    max_velocity,
    max_acceleration,
    settle=True,
    min_acceleration=1.0,
    independent_deceleration=False,
    joint_profile=None,
):
    """Execute in an owned MotionTimer._stream_scope; preserve every waypoint.

    Wait one interval after each submission completes, including the initial
    configuration. Slow submission/scheduling stretches time instead of sending
    overdue points back-to-back. SDK admission is not physical completion.
    A joint_profile also checks real admission intervals and can defer the same
    point without changing its position or waiting while holding the motion lock.
    """
    timer = arm._motion_timer
    if timer._wait_cancelled(0):
        return
    max_velocities = _profile_bounds(max_velocity, len(arm._motors))
    max_accelerations = _profile_bounds(max_acceleration, len(arm._motors))
    velocities, accelerations, decelerations = _read_limits(
        arm,
        max_velocities,
        max_accelerations,
        min_acceleration=min_acceleration,
        independent_deceleration=independent_deceleration,
    )
    change = native.profile_change()
    original_error = None
    try:
        with timer._lock:
            if timer._wait_cancelled(0):
                return
            change.apply(
                lambda: arm.set_velocities(max_velocities),
                lambda: arm.set_accelerations(max_accelerations),
                timer._planner_cancel(),
            )
            if timer._wait_cancelled(0):
                return
            if joint_profile is not None:
                start, speeds, ramps = joint_profile
                arm._point_target_profile = (speeds, ramps)
                arm._stream_target_state = (
                    list(start),
                    [0.0] * len(start),
                    time.perf_counter(),
                )
        stream_positions(arm, waypoints, check_limits=False, settle=settle)
    except BaseException as error:
        original_error = error
        raise
    finally:
        # Stop/disable use the same lock. In particular, an A7lite stop's
        # temporary zero-speed hold must not be overwritten midway by cleanup.
        errors = []
        with timer._lock:
            if joint_profile is not None:
                arm._point_target_profile = None

            def restore(write, values):
                try:
                    write(values)
                except BaseException as error:
                    errors.append(error)
                    logger.error("Failed to restore motion parameters: %s", error)

            change.restore(
                lambda: restore(arm.set_velocities, velocities),
                lambda: restore(arm.set_accelerations, accelerations),
                (lambda: restore(arm.set_decelerations, decelerations))
                if decelerations is not None
                else None,
            )
        if errors and original_error is None:
            raise errors[0]
