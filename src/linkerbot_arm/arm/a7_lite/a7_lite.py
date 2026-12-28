import copy
import functools
import logging
import threading
import time
from contextvars import ContextVar
from typing import Literal

import can
from linkerbot_transport import _native

from linkerbot_arm._transport import arm_dispatcher, close_arm, exit_arm, protocol
from linkerbot_arm._transport.protocol import checked
from linkerbot_arm._transport.targets import (
    ArmMotionQueueMixin,
    TargetQueueMixin,
    start_feedback_slots,
    stop_feedback_slots,
    submit_position_targets,
    submit_targets,
)
from linkerbot_arm.arm.a7_lite.consts import (
    CSP_LIMIT_SPD_MAX,
    CSP_LIMIT_SPD_MIN,
    MAX_ACCELERATION,
    MAX_VELOCITY,
    MIN_ACCELERATION,
    MIN_VELOCITY,
    MOVE_L_DEFAULT_ACCELERATION,
    MOVE_L_DEFAULT_ANGULAR_ACCELERATION,
    MOVE_L_DEFAULT_MAX_ANGULAR_VELOCITY,
    MOVE_L_DEFAULT_MAX_VELOCITY,
)
from linkerbot_arm.arm.common import ControlMode, Pose, State
from linkerbot_arm.arm.common import _lifecycle as life
from linkerbot_arm.arm.common import _native_planning as planning
from linkerbot_arm.arm.common._diagnostics import describe_motor
from linkerbot_arm.arm.common._discovery import raise_missing_motors
from linkerbot_arm.arm.common._joint_trajectory import plan_synchronized_joints
from linkerbot_arm.arm.common._linear_trajectory import (
    check_line_rates,
    line_start,
    plan_bounded_linear,
)
from linkerbot_arm.arm.common._motion import (
    joint_duration,
    point_duration,
    poses_close,
    prepared_batch,
    trapezoidal_duration,
    validate_target,
)
from linkerbot_arm.arm.common._motion import position_targets as _position_targets
from linkerbot_arm.arm.common._stream import (
    plan_linear,
    stream_positions,
    stream_targets,
    wait_target_delivery,
    write_owned_profile,
)
from linkerbot_arm.comm import CanInterface
from linkerbot_arm.enable_state import _EnableInterrupted, _warn_enable
from linkerbot_arm.exceptions import (
    StateError,
    TimeoutError,
    ValidationError,
    _CheckedSendTimeout,
    _EnableRollbackUnconfirmed,
)
from linkerbot_arm.feedback import ArmFeedback, read_feedback
from linkerbot_arm.motion_timer import CancellableHomeMixin, MotionTimer
from linkerbot_arm.polling import PollingPlan, _feedback_plan
from linkerbot_arm.snapshot import _ArmSnapshotMixin

from .motor import A7liteMotor

logger = logging.getLogger(__name__)


class _PollingUnsupported(StateError):
    """No fresh Type2 response to repeated report-OFF requests."""


def _validate_register_angle(index: int, angle: float) -> None:
    """Reject invalid float32 targets before any joint in the batch is sent."""
    try:
        checked(_native.arm_validate_target, (angle,), None)
    except (ValidationError, TypeError, ValueError, OverflowError) as exc:
        raise ValidationError(
            f"Joint {index} angle must be a finite float32 value"
        ) from exc


def _mixed_targets(arm, positions, velocities, kps, kds, torques, check_limits):
    n = len(arm._motors)
    if velocities is None:
        velocities = [0.0] * n
    if torques is None:
        torques = [0.0] * n
    for name, values in (
        ("positions", positions),
        ("velocities", velocities),
        ("kps", kps),
        ("kds", kds),
        ("torques", torques),
    ):
        if len(values) != n:
            raise ValueError(f"{name} count must be {n}, got {len(values)}")
    limits = arm._kx.get_joint_limits() if check_limits else None
    if check_limits and (limits is None or len(limits) != n):
        raise StateError("Joint limit count must match the joint count")
    mit = tuple(
        (v, kp, kd, t) if mode == ControlMode.MIT else None
        for mode, v, kp, kd, t in zip(arm._control_modes, velocities, kps, kds, torques)
    )
    state = arm._native_feedback
    if state is not None:
        try:
            frames = checked(state.encode_targets, positions, limits, mit)
        except (TypeError, OverflowError) as error:
            raise ValidationError(
                "Mixed joint target values must be finite numbers"
            ) from error
        return prepared_batch(arm._motors, positions, frames, extended=True, mit=mit)

    # Injected transports retain their individual motor hooks. Validation
    # still occurs for the entire batch before preparing the first frame.
    checked(_native.arm_validate_target, positions, limits)
    for i, fields in enumerate(mit):
        if fields is not None:
            arm._validate_mit_joint(i, positions[i], *fields)
    return tuple(
        motor._prepare_angle(angle)
        if fields is None
        else motor._prepare_mit(angle, *fields)
        for motor, angle, fields in zip(arm._motors, positions, mit)
    )


def _guard_not_moving(method):
    @functools.wraps(method)
    def wrapper(self: "A7lite", *args, **kwargs):
        if self.is_moving():
            raise StateError("Cannot start new motion while arm is moving.")
        return method(self, *args, **kwargs)

    return wrapper


_point_target_arm = ContextVar("lite_point_target_arm", default=None)


def _guard_target_admission(method):
    @functools.wraps(method)
    def wrapper(self, *args, **kwargs):
        with self._motion_timer._lock:
            self._require_target_admission()
            return method(self, *args, **kwargs)

    return wrapper


def _guard_parameters(method):
    @functools.wraps(method)
    def wrapper(self, *args, **kwargs):
        with self._motion_timer._lock:
            self._require_connection()
            if (
                self.is_moving()
                and _point_target_arm.get() is not self
                and not self._motion_timer._is_worker_thread()
            ):
                raise StateError("Cannot change profiles during an SDK motion")
            return method(self, *args, **kwargs)

    return wrapper


class A7lite(ArmMotionQueueMixin, CancellableHomeMixin, _ArmSnapshotMixin):
    _model_key = "a7_lite"

    def __init__(
        self,
        side: Literal["left", "right"],
        interface_name: str,
        interface_type: str = "socketcan",
        tcp_offset: list[float] = [0.0, 0.0, 0.0],
        world_frame: Literal["urdf", "maestro"] = "urdf",
    ) -> None:
        if side not in ("left", "right"):
            raise ValueError(f"side must be 'left' or 'right', got {side!r}")
        if world_frame not in ("urdf", "maestro"):
            raise ValueError(
                f"world_frame must be 'urdf' or 'maestro', got {world_frame!r}"
            )
        with arm_dispatcher(
            self,
            self._model_key,
            side,
            interface_name,
            interface_type,
            defer_receive=True,
        ) as self._can_dispatcher:
            self._motors = [
                A7liteMotor(id, self._can_dispatcher)
                for id, _ in protocol.native.joints(self._model_key, side)
            ]
            from linkerbot_arm.arm.kinetix import ArmKinetix

            self._kx: ArmKinetix = ArmKinetix.from_builtin(
                self._model_key, side, tcp_offset=tcp_offset, world_frame=world_frame
            )
            # Per-joint run_mode; None means "not set yet" (enable defaults to all PP).
            self._control_modes: list[ControlMode | None] | None = None
            self._requested_control_modes: list[ControlMode] | None = None
            self._motion_timer = MotionTimer()
            self._closed: bool = False
            self._polling = False
            self._initialize_native()

    def _initialize_native(self):
        dispatcher = self._can_dispatcher
        missing, parameters, elapsed, feedback = dispatcher._read_lite_startup()
        raise_missing_motors(self._motors, missing, elapsed)
        now = time.time()
        for motor, state in zip(self._motors, parameters):
            motor._apply_initial_state(state, now)
        for i, identifier, received, sample in feedback:
            self._motors[i]._apply_feedback(identifier, received, sample)
        dispatcher._start_receiver()

    @property
    def _native_feedback(self):
        return getattr(self._motors[0], "_lite_state", None)

    def start_polling(self, plan: PollingPlan) -> None:
        """Set the complete-state target rate, disabling unsolicited reports.

        A7 Lite firmware must reply to repeated report-OFF (Type24) with measured
        Type2 state. Fresh control feedback can replace a query on that axis;
        without it, poll at the configured rate. No Flash writes. Queued
        batches do not accumulate and missed ticks are not sent in a burst.
        """
        # Type2 always contains both joint state and temperature.
        interval_s = _feedback_plan("A7 Lite", plan, self._model_key)[0]
        with self._motion_timer._lock:
            self._require_connection()
            self.stop_polling()
            if interval_s is None:
                return
            dispatcher = self._can_dispatcher
            queries = tuple(
                can.Message(arbitration_id=identifier, is_extended_id=True, data=data)
                for identifier, data in self._native_feedback.report_off_queries()
            )
            try:
                dispatcher._configure_lite_report_off()
            except life.native.StateError as error:
                raise _PollingUnsupported(str(error)) from error

            slots = None
            if plan.joint_state_hz:
                slots = start_feedback_slots(dispatcher, interval_s, self._motors)
            try:
                dispatcher._arm_cycle.poll_lite(self, queries, interval_s, slots)
            except BaseException:
                if slots is not None:
                    slots.close()
                raise
            self._polling = True

    def stop_polling(self) -> None:
        """Stop explicit polling; leave unsolicited reports disabled."""
        with self._motion_timer._lock:
            if not getattr(self, "_polling", False):
                return
            stop_feedback_slots(self._can_dispatcher)
            self._can_dispatcher._arm_cycle.remove(self)
            self._polling = False

    @property
    def control_modes(self) -> list[ControlMode | None] | None:
        """Confirmed modes; an individual ``None`` means the mode is unknown."""
        if self._control_modes is None:
            return None
        return list(self._control_modes)

    def _all_modes_are(self, mode: ControlMode) -> bool:
        modes = self._control_modes
        return modes is not None and all(m == mode for m in modes)

    def _any_mode_is(self, mode: ControlMode) -> bool:
        modes = self._control_modes
        return modes is not None and any(m == mode for m in modes)

    def _wait_reporting_data(self, timeout_s: float = 1.0) -> None:
        """Wait for all motors to receive reporting data.

        Polls until every motor has received at least one reporting
        frame (angle, velocity, torque, temperature), or raises
        StateError on timeout.
        """
        deadline = time.perf_counter() + timeout_s
        while time.perf_counter() < deadline:
            if all(motor.has_reporting_data() for motor in self._motors):
                return
            time.sleep(0.01)

        missing = [
            describe_motor(m._id) for m in self._motors if not m.has_reporting_data()
        ]
        raise StateError(
            f"{', '.join(missing)} did not report data within {timeout_s}s. "
            f"Check that reporting is enabled and CAN bus is healthy."
        )

    def _on_bus_error(self, error: Exception) -> None:
        self._bus_error = error
        self._closed = True

    @property
    def can_interface(self) -> CanInterface:
        """CAN interface this arm is bound to."""
        return self._can_dispatcher.can_interface

    def is_moving(self) -> bool:
        return self._motion_timer.is_moving()

    def wait_motion_done(self) -> None:
        self._motion_timer.wait_done()
        if self._all_modes_are(ControlMode.CSP):
            self._motion_timer._wait_worker_done(report_error=True)

    def set_control_mode(self, mode: ControlMode) -> None:
        """Set all joints to the same mode; disable explicitly to change modes."""
        self.set_control_modes([mode] * len(self._motors))

    def set_control_modes(self, modes: list[ControlMode]) -> None:
        """Set PP/MIT/CSP per joint. Matching modes need no write or stop."""
        n = len(self._motors)
        if len(modes) != n:
            raise ValueError(f"modes count must be {n}, got {len(modes)}")
        for i, mode in enumerate(modes):
            if mode not in (ControlMode.PP, ControlMode.MIT, ControlMode.CSP):
                raise ValidationError(
                    "A7lite only supports ControlMode.PP, ControlMode.MIT, "
                    f"and ControlMode.CSP, got joint {i}={mode!r}"
                )
        with self._motion_timer._lock:
            self._require_connection()
            self._configure_modes(modes)

    def _read_drive_states(self) -> list[tuple[bool, int]]:
        return [motor._query_drive_state() for motor in self._motors]

    def _read_axis_run_mode(self, i, *, allow_timeout=False):
        motor = self._motors[i]
        if self._control_modes is None:
            self._control_modes = [None] * len(self._motors)
        try:
            raw = motor._read_run_mode()
        except TimeoutError as error:
            self._control_modes[i] = None
            if not allow_timeout:
                raise
            _warn_enable(motor, error)
            return None
        except StateError:
            self._control_modes[i] = None
            raise
        self._cache_run_mode(i, raw)
        return raw

    def _cache_run_mode(self, i, raw):
        if self._control_modes is None:
            self._control_modes = [None] * len(self._motors)
        self._control_modes[i] = next(
            (
                mode
                for mode, value in A7liteMotor._CONTROL_MODE_MAP.items()
                if raw == value
            ),
            None,
        )

    def _write_axis_mode(self, i, mode, *, allow_timeout=False):
        self._control_modes[i] = None
        motor = self._motors[i]
        motor.set_control_mode(mode)
        raw = self._read_axis_run_mode(i, allow_timeout=allow_timeout)
        if raw is not None and self._control_modes[i] != mode:
            raise StateError(f"Motor {motor._id} did not confirm run_mode {mode.name}")
        return raw is not None

    def _configure_modes(self, modes):
        self._can_dispatcher._configure_lite_modes(
            [mode.name for mode in modes],
            self.is_moving(),
            self._cache_run_mode,
        )
        self._requested_control_modes = list(modes)

    def enable(self) -> None:
        """Enable drives; missing confirmation warns and leaves other axes active."""
        self._enable_checked()

    def _enable_checked(self) -> bool:
        with self._enable_scope():
            self._require_connection()
            if getattr(self, "_enable_rollback_pending", False):
                raise _EnableRollbackUnconfirmed(
                    "A7 Lite enable rollback is unconfirmed; call disable before enabling"
                )
            states = []
            for motor in self._motors:
                try:
                    state = motor._query_drive_state()
                    motor._enabled = state[0]
                    motor._enable_pending = False
                    states.append(state)
                except _CheckedSendTimeout:
                    raise
                except (TimeoutError, StateError):
                    motor._enabled = None
                    sample = motor._enable_feedback
                    states.append(
                        (None, sample.fault_code if sample is not None else 0)
                    )
            enabled = [state for state, _ in states]
            known = life.inspect_active(
                self,
                enabled,
                A7liteMotor._CONTROL_MODE_MAP,
                lite=True,
                faults=[fault or 0 for _, fault in states],
            )
            if known is not None:
                self._require_connection()
                if len(known) == len(self._motors):
                    self._requested_control_modes = list(self._control_modes)
                return False
            if self.is_moving():
                raise StateError("Cannot enable while a motion is still active")
            self._motion_timer.cancel()
            modes = getattr(self, "_requested_control_modes", None) or [
                self._joint_mode(i) or ControlMode.PP for i in range(len(self._motors))
            ]
            ready = life.prepare_enable(
                self, enabled, modes, A7liteMotor._CONTROL_MODE_MAP, lite=True
            )
            self._requested_control_modes = list(modes)
            if self._motion_timer._halted or self._has_cancelled_motion_target():
                # When reenabling after disable, seed the drives from measured
                # position so an unfinished pre-stop command cannot take over.
                ready = self._seed_enable_positions(ready)
            attempted = []
            try:
                life.enable_axes(self._motors, ready, enabled, attempted=attempted)
                self._require_connection()
            except _EnableInterrupted:
                raise
            except BaseException as error:
                failures = [
                    f"motor {motor._id}: {failure}"
                    for motor, failure in life.disable_motors(
                        self._motors, attempted, confirm=True
                    )
                ]
                for detail in failures:
                    logger.error("A7 Lite enable rollback failed for %s", detail)
                if failures:
                    self._enable_rollback_pending = True
                    self._pause_motion_targets()
                if failures and isinstance(error, Exception):
                    raise _EnableRollbackUnconfirmed(
                        f"A7 Lite enable failed: {error}; rollback unconfirmed: "
                        + "; ".join(failures)
                    ) from error
                raise
            return True

    def disable(self) -> None:
        with self._software_stop(disable=True):
            pending = getattr(self, "_enable_rollback_pending", False)
            errors = life.disable_motors(self._motors, confirm=pending)
            if errors:
                raise errors[0][1]
            self._enable_rollback_pending = False

    # def get_error(self) -> A7liteError: ...

    def reset_error(self) -> None:
        """Clear faults only when all drives are stopped (A7 Lite Type4 is a stop)."""
        with self._motion_timer._lock:
            self._require_connection()
            states = self._read_drive_states()
            if self.is_moving() or any(enabled for enabled, _ in states):
                raise StateError(
                    "Disable A7 Lite before reset_error; Type4 also stops the drive"
                )
            for motor in self._motors:
                motor.reset_error()
                motor._confirm_drive_state(False, fault_free=True)

    def emergency_stop(self) -> None:
        """Cancel motion and request a hold without changing drive parameters."""
        with self._software_stop():
            self._hold_possible_joints(
                lambda i, motor, mode: self._hold_joint(motor, mode)
            )

    @staticmethod
    def _hold_position(motor):
        if isinstance(motor._dispatcher, TargetQueueMixin):
            return ArmMotionQueueMixin._fresh_hold_angle(motor)
        try:
            position = motor.angle.angle
        except AttributeError as error:
            raise StateError(
                "Position feedback is unavailable for a stop hold"
            ) from error
        _validate_register_angle(motor._id, position)
        return position

    def _hold_joint(self, motor, mode):
        if mode == ControlMode.MIT:
            submit_targets(
                (self._prepare_mit_hold(motor, self._hold_position(motor)),),
                enforce_age=False,
            )
        else:
            # Motor-level holds bypass ordinary soft limits and target-age
            # admission; a measured position outside a configured limit must
            # not cause an intended stop to be rejected.
            motor.set_angle(self._hold_position(motor))

    def _prepare_position_hold(self, i, motor):
        position = self._hold_position(motor)
        if self._joint_mode(i) == ControlMode.MIT:
            return self._prepare_mit_hold(motor, position)
        return motor._prepare_angle(position)

    def _prepare_mit_hold(self, motor: A7liteMotor, position):
        """Prepare a Type1 MIT hold at the measured position."""
        kp, kd = protocol.native.mit_hold(motor.mit_kp or 0.0, motor.mit_kd or 0.0)
        return motor._prepare_mit(position, 0.0, kp, kd, 0.0)

    def _require_target_admission(self):
        self._require_connection()
        self._motion_timer._require_admission()
        if self.is_moving() and not self._motion_timer._is_worker_thread():
            raise StateError("Cannot submit external targets during an SDK motion")

    def _require_connection(self):
        if getattr(self, "_closed", False) or (
            getattr(self, "_closing", False)
            and not self._motion_timer._is_worker_thread()
        ):
            raise StateError("A7lite connection is closed or closing")

    def _require_motion_admission(self):
        self._require_connection()
        self._motion_timer._require_admission()

    def _admit_point_target(self, target, *, check_limits=True):
        previous = _point_target_arm.set(self)
        try:
            self._set_angles(target, check_limits=check_limits)
        finally:
            _point_target_arm.reset(previous)

    def set_angles(self, angles: list[float]) -> None:
        """Stream a seven-joint PP/CSP target; replace any unstarted target."""
        with self._motion_timer._lock:
            self._require_direct_target()
            submit_position_targets(_position_targets(self, angles))

    @_guard_target_admission
    def _set_angles(self, angles: list[float], *, check_limits: bool = True) -> None:
        if self._motion_timer._is_worker_thread() or _point_target_arm.get() is self:
            self._require_joints_ready()
        submit_targets(
            _position_targets(self, angles, check_limits=check_limits),
            use_feedback_slot=_point_target_arm.get() is not self,
        )

    def _validate_mit_joint(
        self,
        i: int,
        p: float,
        v: float,
        kp: float,
        kd: float,
        t: float,
    ) -> None:
        checked(protocol.native.mit_validate, i, (p, v, kp, kd, t))

    @_guard_target_admission
    def set_mits(
        self,
        positions: list[float],
        *,
        kps: list[float],
        kds: list[float],
        velocities: list[float] | None = None,
        torques: list[float] | None = None,
        check_limits: bool = True,
    ) -> None:
        """Stream one MIT / 运控 command to all 7 joints (A7 Lite extended-frame type 1).

        Must be called after ``set_control_mode(ControlMode.MIT)`` and
        ``enable()``. Host should call this periodically (typically
        ≥100 Hz); do not rely on PP ``move_j`` / ``set_angles``.

        For mixed PP/MIT/CSP arms, use :meth:`stream_joint_targets` instead.

        Args:
            positions: Desired joint angles (rad), length 7.
            kps: Position gains within MIT_AXIS_LIMITS for each joint.
            kds: Velocity gains within MIT_AXIS_LIMITS for each joint.
            velocities: Desired joint velocities (rad/s); default all zeros.
            torques: Feed-forward torques (N·m); default all zeros.
            check_limits: If True, enforce URDF joint soft limits on
                ``positions``.

        Raises:
            StateError: If control mode is not MIT on every joint.
            ValidationError: If lengths or value ranges are invalid.
        """
        if not self._all_modes_are(ControlMode.MIT):
            raise StateError(
                "set_mits() requires all joints in ControlMode.MIT; "
                "call set_control_mode(ControlMode.MIT) then enable(), "
                "or use stream_joint_targets() for mixed modes"
            )
        self._require_joints_ready(position=False)
        submit_targets(
            _mixed_targets(self, positions, velocities, kps, kds, torques, check_limits)
        )

    @_guard_target_admission
    def stream_joint_targets(
        self,
        positions: list[float],
        *,
        kps: list[float] | None = None,
        kds: list[float] | None = None,
        velocities: list[float] | None = None,
        torques: list[float] | None = None,
        check_limits: bool = True,
    ) -> None:
        """Stream one cycle of targets with per-joint PP/MIT/CSP dispatch.

        - ``MIT`` joints: A7 Lite Type1 ``set_mit(p, v, kp, kd, t_ff)``
        - ``PP`` / ``CSP`` joints: register ``loc_ref`` via ``set_angle``

        Must be called after :meth:`set_control_modes` / :meth:`set_control_mode`
        and :meth:`enable`. Host should call this periodically (≥100 Hz) when
        any joint is in MIT or CSP.
        """
        if self._control_modes is None:
            raise StateError(
                "stream_joint_targets() requires set_control_modes() / "
                "set_control_mode() before enable()"
            )
        self._require_joints_ready(position=False)
        n = len(self._motors)
        submit_targets(
            _mixed_targets(
                self,
                positions,
                velocities,
                [0.0] * n if kps is None else kps,
                [0.0] * n if kds is None else kds,
                torques,
                check_limits,
            ),
            use_feedback_slot=True,
        )

    @_guard_target_admission
    def set_csp_angles(
        self,
        angles: list[float],
        *,
        check_limits: bool = True,
    ) -> None:
        """Stream CSP position targets to all 7 joints (``loc_ref`` / ``0x7016``).

        Must be called after ``set_control_mode(ControlMode.CSP)`` and
        ``enable()``. Host should call this periodically (typically
        ≥100 Hz). Set velocity cap first with :meth:`set_limit_spds`.

        Args:
            angles: Desired joint angles (rad), length 7.
            check_limits: If True, enforce URDF joint soft limits.

        Raises:
            StateError: If control mode is not CSP on every joint.
            ValidationError: If lengths or angles are invalid.
        """
        if not self._all_modes_are(ControlMode.CSP):
            raise StateError(
                "set_csp_angles() requires all joints in ControlMode.CSP; "
                "call set_control_mode(ControlMode.CSP) then enable(), "
                "or use stream_joint_targets() for mixed modes"
            )
        self._require_joints_ready()
        self._set_angles(angles, check_limits=check_limits)

    @_guard_parameters
    def set_limit_spds(self, limit_spds: list[float]) -> None:
        """Set CSP velocity limits (``0x7017``) for all joints, rad/s."""
        if len(limit_spds) != len(self._motors):
            raise ValueError(f"limit_spds count must be 7, got {len(limit_spds)}")
        for i, spd in enumerate(limit_spds):
            if not (CSP_LIMIT_SPD_MIN <= spd <= CSP_LIMIT_SPD_MAX):
                raise ValidationError(
                    f"Joint {i} CSP limit_spd {spd} out of range "
                    f"[{CSP_LIMIT_SPD_MIN}, {CSP_LIMIT_SPD_MAX}]"
                )
        for motor, spd in zip(self._motors, limit_spds):
            motor.set_limit_spd(spd)

    def get_limit_spds(self) -> list[float]:
        """Return cached CSP velocity limits (rad/s) for all joints."""
        return [motor.limit_spd for motor in self._motors]

    @_guard_parameters
    def set_velocities(self, velocities: list[float]) -> None:
        if len(velocities) != len(self._motors):
            raise ValueError(f"Velocities count must be 7, got {len(velocities)}")
        for i, v in enumerate(velocities):
            if not (MIN_VELOCITY <= v <= MAX_VELOCITY):
                raise ValidationError(
                    f"Joint {i} velocity {v} out of range [{MIN_VELOCITY}, {MAX_VELOCITY}]"
                )
        if write_owned_profile(
            self, velocities, velocity=True, motor_types=(A7liteMotor,)
        ):
            return
        for motor, velocity in zip(self._motors, velocities):
            motor.set_velocity(velocity)

    @_guard_parameters
    def set_accelerations(self, accelerations: list[float]) -> None:
        if len(accelerations) != len(self._motors):
            raise ValueError(f"Accelerations count must be 7, got {len(accelerations)}")
        for i, a in enumerate(accelerations):
            if not (MIN_ACCELERATION <= a <= MAX_ACCELERATION):
                raise ValidationError(
                    f"Joint {i} acceleration {a} out of range [{MIN_ACCELERATION}, {MAX_ACCELERATION}]"
                )
        if write_owned_profile(
            self, accelerations, velocity=False, motor_types=(A7liteMotor,)
        ):
            return
        for motor, acceleration in zip(self._motors, accelerations):
            motor.set_acceleration(acceleration)

    def _read_feedback(self) -> ArmFeedback:
        """Read cached measured joints with monotonic reception times, without I/O."""
        return read_feedback(self)

    def get_state(self) -> State:
        return State(
            pose=self.get_pose(),
            joint_angles=[motor.angle for motor in self._motors],
            joint_control_angles=[motor.control_angle for motor in self._motors],
            joint_velocities=[motor.velocity for motor in self._motors],
            joint_control_velocities=[motor.control_velocity for motor in self._motors],
            joint_control_acceleration=[
                motor.control_acceleration for motor in self._motors
            ],
            joint_torques=[motor.torque for motor in self._motors],
            joint_temperatures=[motor.temperature for motor in self._motors],
        )

    def get_angles(self) -> list[float]:
        return [motor.angle.angle for motor in self._motors]

    def get_control_angles(self) -> list[float]:
        return [motor.control_angle.angle for motor in self._motors]

    def get_velocities(self) -> list[float]:
        return [motor.velocity.velocity for motor in self._motors]

    def get_control_velocities(self) -> list[float]:
        return [motor.control_velocity.velocity for motor in self._motors]

    def get_control_acceleration(self) -> list[float]:
        return [motor.control_acceleration.acceleration for motor in self._motors]

    def get_torques(self) -> list[float]:
        return [motor.torque.torque for motor in self._motors]

    def get_temperatures(self) -> list[float]:
        return [motor.temperature.temperature for motor in self._motors]

    def get_pose(self) -> Pose:
        return self._kx.forward_kinematics(self.get_angles())

    def home(self, *, blocking: bool = True) -> None:
        """Move all joints to zero; a stopped arm must be resumed first."""
        self.move_j([0.0] * len(self._motors), blocking=blocking)

    def _require_csp_motion(self, *, recovering=False):
        self._require_connection()
        if not self._all_modes_are(ControlMode.CSP):
            raise StateError("CSP planning requires all seven joints in CSP mode")
        if recovering:
            if not getattr(self, "_recovering_home", False):
                raise StateError("CSP home recovery was cancelled")
        else:
            self._require_motion_admission()
        self._require_joints_ready()

    def _csp_start_angles(self, expected=None):
        feedback = self._read_feedback()
        if not feedback.is_fresh(0.5):
            raise StateError("CSP planning requires fresh complete joint feedback")
        angles = [joint.angle for joint in feedback.joints]
        validate_target(self, angles)
        if expected is not None:
            if not planning.csp_start_matches(angles, expected):
                raise StateError("CSP path start does not match measured joints")
            self._require_joints_ready()
        return angles

    def _csp_profiles(self):
        try:
            speeds = self.get_limit_spds()
            ramps = self.get_control_acceleration()
        except AttributeError as error:
            raise StateError(
                "CSP speed or acceleration limit is unavailable"
            ) from error
        for values, maximum, name in (
            (speeds, CSP_LIMIT_SPD_MAX, "set_limit_spds()"),
            (ramps, MAX_ACCELERATION, "set_accelerations()"),
        ):
            if not planning.valid_profile(values, [maximum] * len(self._motors)):
                raise StateError(f"CSP planning requires positive limits from {name}")
        return speeds, ramps, ramps

    def _require_legacy_motion(self):
        self._require_motion_admission()
        if self._any_mode_is(ControlMode.CSP):
            raise StateError(
                "Planned motion requires all joints in CSP or the legacy PP path; "
                "use stream_joint_targets() for mixed modes"
            )
        self._require_joints_ready()

    def _run_csp_point(self, plan, *, blocking):
        recovering = (
            getattr(self, "_recovering_home", False)
            and getattr(self, "_recovery_owner", None) == threading.get_ident()
        )
        timer = self._motion_timer

        def guard():
            self._require_csp_motion(recovering=recovering)
            if recovering:
                self._home_admitted = True

        def execute():
            try:
                if not wait_target_delivery(self):
                    return
                start = self._csp_start_angles()
                profiles = self._csp_profiles()
                target = plan(start)
                validate_target(self, target)
                points = plan_synchronized_joints(
                    start, target, profiles, cancelled=lambda: timer._wait_cancelled(0)
                )
                stream_positions(
                    self,
                    points,
                    check_limits=False,
                    joint_profile=(start, *profiles),
                    wait_for_delivery=True,
                    before_first_target=lambda: self._csp_start_angles(expected=start),
                )
            except BaseException:
                if recovering:
                    try:
                        self.emergency_stop()
                    except BaseException:
                        logger.exception("CSP home recovery cleanup also failed")
                raise

        timer._run_stream(execute, blocking=blocking, guard=guard)

    @_guard_not_moving
    def move_j(
        self,
        target_joints: list[float],
        *,
        blocking: bool = True,
    ) -> None:
        """Move to target joint angles using PP or a synchronized CSP path.

        PP sends one target per motor and estimates the duration. With all
        joints in CSP, the SDK plans and streams the position waypoints.

        Args:
            target_joints: Target angles (rad) for all 7 joints.
            blocking: If True, block until motion completes.
        """
        validate_target(self, target_joints)
        if self._all_modes_are(ControlMode.CSP):
            target = list(target_joints)
            self._run_csp_point(lambda _: target, blocking=blocking)
            return
        self._motion_timer._plan_and_start(
            lambda: target_joints,
            lambda target: point_duration(self, target),
            lambda target: self._admit_point_target(target),
            guard=self._require_legacy_motion,
        )
        if blocking:
            self.wait_motion_done()

    @_guard_not_moving
    def move_p(
        self,
        target_pose: Pose,
        *,
        current_angles: list[float] | None = None,
        blocking: bool = True,
    ) -> None:
        """Move to target pose (point-to-point).

        Solves IK for the target pose, then delegates to move_j.
        The end-effector path is NOT guaranteed to be a straight line.

        Args:
            target_pose: Desired end-effector pose (position in m, orientation in rad).
            current_angles: Current joint angles (rad) for IK seeding;
                read from motors if None.
            blocking: If True, block until motion completes.
        """

        if self._all_modes_are(ControlMode.CSP):
            pose = copy.deepcopy(target_pose)
            seed = None if current_angles is None else list(current_angles)
            self._run_csp_point(
                lambda start: self.inverse_kinematics(
                    pose, current_angles=start if seed is None else seed
                ),
                blocking=blocking,
            )
            return

        def plan():
            angles = self.get_angles() if current_angles is None else current_angles
            target = self.inverse_kinematics(target_pose, current_angles=angles)
            validate_target(self, target)
            return target

        self._motion_timer._plan_and_start(
            plan,
            lambda target: point_duration(self, target),
            lambda target: self._admit_point_target(target, check_limits=False),
            guard=self._require_legacy_motion,
        )
        if blocking:
            self.wait_motion_done()

    @_guard_not_moving
    def move_l(
        self,
        target_pose: Pose,
        *,
        max_velocity: float = MOVE_L_DEFAULT_MAX_VELOCITY,
        max_angular_velocity: float = MOVE_L_DEFAULT_MAX_ANGULAR_VELOCITY,
        acceleration: float = MOVE_L_DEFAULT_ACCELERATION,
        angular_acceleration: float = MOVE_L_DEFAULT_ANGULAR_ACCELERATION,
        current_pose: Pose | None = None,
        current_angles: list[float] | None = None,
    ) -> None:
        """Move the end-effector along a straight line in Cartesian space.

        ArmKinetix.plan_move_l completes and validates the entire plan before
        streaming. Submissions are separated by at least 10 ms; scheduling or
        send delays stretch the trajectory instead of triggering catch-up.
        PP temporarily raises and restores the drive's profile limits.
        CSP checks the full line against host joint limits and writes no PP
        registers. Completion is not a measurement of physical arrival.

        Args:
            target_pose: Desired end-effector pose (position in m, orientation in rad).
            max_velocity: Peak translational velocity (m/s).
            max_angular_velocity: Peak angular velocity (rad/s).
            acceleration: Translational acceleration (m/s^2).
            angular_acceleration: Angular acceleration (rad/s^2).
            current_pose: Starting pose (position in m, orientation in rad);
                read from motors if None.
            current_angles: Starting joint angles (rad); read from motors if None.
        """
        check_line_rates(
            max_velocity, max_angular_velocity, acceleration, angular_acceleration
        )

        csp = self._all_modes_are(ControlMode.CSP)
        with self._motion_timer._stream_scope(
            guard=self._require_csp_motion if csp else self._require_legacy_motion
        ) as active:
            if not active:
                return
            if csp:
                if current_pose is not None and current_angles is None:
                    raise ValueError(
                        "current_angles must be provided when current_pose is specified."
                    )
                if not wait_target_delivery(self):
                    return
                measured = self._csp_start_angles()
                if current_angles is not None:
                    validate_target(self, current_angles)
                    if not planning.csp_start_matches(measured, current_angles):
                        raise StateError(
                            "CSP MoveL start does not match measured joints"
                        )
                current_angles = measured
                current_pose = self._kx.forward_kinematics(measured)
                profiles = self._csp_profiles()
                waypoints, _ = plan_bounded_linear(
                    self,
                    current_pose,
                    current_angles,
                    target_pose,
                    profiles=profiles,
                    max_velocity=max_velocity,
                    acceleration=acceleration,
                    max_angular_velocity=max_angular_velocity,
                    angular_acceleration=angular_acceleration,
                )
                if waypoints:
                    stream_positions(
                        self,
                        waypoints,
                        check_limits=False,
                        joint_profile=(measured, *profiles),
                        wait_for_delivery=True,
                        before_first_target=lambda: self._csp_start_angles(
                            expected=measured
                        ),
                    )
                return
            current_angles, current_pose = line_start(
                self, current_angles, current_pose
            )

            waypoints = plan_linear(
                self,
                current_pose,
                current_angles,
                target_pose,
                max_velocity=max_velocity,
                acceleration=acceleration,
                max_angular_velocity=max_angular_velocity,
                angular_acceleration=angular_acceleration,
            )
            if waypoints:
                stream_targets(
                    self,
                    waypoints,
                    max_velocity=MAX_VELOCITY,
                    max_acceleration=MAX_ACCELERATION,
                )

    @staticmethod
    def _poses_close(
        a: Pose, b: Pose, pos_tol: float = 1e-3, rot_tol: float = 1e-2
    ) -> bool:
        return poses_close(a, b, pos_tol, rot_tol)

    @staticmethod
    def _trapezoidal_duration(
        distance: float, speed: float, acceleration: float
    ) -> float:
        """Compute trapezoidal-profile duration for a single axis.

        Args:
            distance: Total travel distance (m or rad).
            speed: Maximum velocity (m/s or rad/s).
            acceleration: Acceleration (m/s² or rad/s²).

        Returns:
            Motion duration (s).
        """
        return trapezoidal_duration(distance, speed, acceleration)

    def _move_duration(
        self,
        current_angles: list[float],
        target_angles: list[float],
        control_speeds: list[float],
        control_accelerations: list[float],
    ) -> float:
        """Compute the maximum trapezoidal-profile duration across all joints.

        Args:
            current_angles: Current joint angles (rad).
            target_angles: Target joint angles (rad).
            control_speeds: Per-joint velocity limits (rad/s).
            control_accelerations: Per-joint acceleration limits (rad/s²).

        Returns:
            Duration (s) of the slowest joint.
        """
        return joint_duration(
            current_angles, target_angles, control_speeds, control_accelerations
        )

    def forward_kinematics(self, angles: list[float]) -> Pose:
        """Compute the TCP pose from joint angles.

        Args:
            angles: Joint angles (rad).

        Returns:
            :class:`Pose` (position in m, orientation in rad).
        """
        return self._kx.forward_kinematics(angles)

    def inverse_kinematics(
        self,
        pose: Pose,
        *,
        current_angles: list[float] | None = None,
    ) -> list[float]:
        """Solve IK for a desired TCP pose.

        Args:
            pose: Target TCP pose (position in m, orientation in rad).
            current_angles: Joint angles (rad) as IK seed;
                read from motors if None.

        Returns:
            Solved joint angles (rad).
        """
        current_angles = (
            current_angles if current_angles is not None else self.get_angles()
        )
        return self._kx.inverse_kinematics(pose, current_angles=current_angles)

    @_guard_parameters
    def calibrate_zero(self) -> None:
        self.reset_error()
        for motor in self._motors:
            motor.calibrate_zero()

    def set_position_kps(self, kps: list[float]) -> None:
        if len(kps) != len(self._motors):
            raise ValueError(f"KPS count must be 7, got {len(kps)}")
        for motor, kp in zip(self._motors, kps):
            motor.set_position_kp(kp)

    def set_velocity_kps(self, kps: list[float]) -> None:
        if len(kps) != len(self._motors):
            raise ValueError(f"KPS count must be 7, got {len(kps)}")
        for motor, kp in zip(self._motors, kps):
            motor.set_velocity_kp(kp)

    def set_velocity_kis(self, kis: list[float]) -> None:
        if len(kis) != len(self._motors):
            raise ValueError(f"KIS count must be 7, got {len(kis)}")
        for motor, ki in zip(self._motors, kis):
            motor.set_velicity_ki(ki)

    def set_velocity_filt_gains(self, gains: list[float]) -> None:
        if len(gains) != len(self._motors):
            raise ValueError(f"Gains count must be 7, got {len(gains)}")
        for motor, gain in zip(self._motors, gains):
            motor.set_velocity_filt_gain(gain)

    def close(self) -> None:
        """Release CAN resources; failures are raised and close may be retried."""
        close_arm(self)

    @_guard_parameters
    def set_joint_limits(self, limits: list[tuple[float, float]]) -> None:
        self._kx.set_joint_limits(limits)

    def get_joint_limits(self) -> list[tuple[float, float]]:
        return self._kx.get_joint_limits()

    def __enter__(self) -> "A7lite":
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        return exit_arm(self, exc_val)
