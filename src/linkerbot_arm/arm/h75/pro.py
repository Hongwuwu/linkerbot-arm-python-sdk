"""H75 Pro API over the native arm device."""

from __future__ import annotations

import logging
import math
import threading
from collections.abc import Mapping
from copy import deepcopy
from dataclasses import replace
from typing import TYPE_CHECKING, Literal, NamedTuple

from linkerbot_transport import SendOutcome, _native
from linkerbot_transport._native_tx import microseconds, python_time
from linkerbot_transport.can import CanInterface, CANTransport
from linkerbot_transport.errors import DeviceFaultError
from linkerbot_transport.native import NativeDevice

from linkerbot_arm._transport import (
    _finish_cancelled_worker,
    _validate_backend,
    exit_arm,
    protocol,
)
from linkerbot_arm._transport.can import _raise_mapped
from linkerbot_arm._transport.targets import MotionQueueHealth
from linkerbot_arm.arm.common._linear_trajectory import check_line_rates
from linkerbot_arm.arm.common.control_mode import ControlMode
from linkerbot_arm.arm.common.model import Pose
from linkerbot_arm.arm.h75.consts import (
    MOVE_L_DEFAULT_ACCELERATION,
    MOVE_L_DEFAULT_ANGULAR_ACCELERATION,
    MOVE_L_DEFAULT_MAX_ANGULAR_VELOCITY,
    MOVE_L_DEFAULT_MAX_VELOCITY,
)
from linkerbot_arm.enable_state import (
    ArmEnableState,
    JointEnableState,
    _validate_timeout,
)
from linkerbot_arm.exceptions import CANError, StateError, TimeoutError, ValidationError
from linkerbot_arm.motion_timer import MotionTimer
from linkerbot_arm.polling import PollingPlan
from linkerbot_arm.snapshot import ArmSnapshot, _generations, _validate_snapshot_wait

if TYPE_CHECKING:
    from linkerbot_arm.arm.kinetix import ArmKinetix

logger = logging.getLogger(__name__)


class _MotorFeedback(NamedTuple):
    sequence: int
    captured_at_s: float
    motor_turns: tuple[float, ...]
    velocity_fractions: tuple[float, ...]
    currents_a: tuple[float, ...]


class _AxisDiagnostics(NamedTuple):
    motor_id: int
    enabled: bool
    mode: int
    motor_temperature_c: float
    driver_temperature_c: float
    bus_voltage_v: float
    current_full_scale_a: float
    alarm_payload: bytes


class H75Pro:
    """Connect to an explicitly selected Pro. Construction sends no drive commands."""

    _model_key = "h75_pro"

    def __init__(
        self,
        side: Literal["left", "right"],
        interface_name: str,
        interface_type: str = "socketcan",
        tcp_offset: list[float] | None = None,
        world_frame: Literal["urdf", "maestro"] = "urdf",
        *,
        motor_turns_per_joint_turn: list[float] | None = None,
        motor_zero_turns: list[float] | None = None,
    ) -> None:
        if side not in ("left", "right") or world_frame not in ("urdf", "maestro"):
            raise ValidationError("Invalid H75 Pro side or world frame")
        _validate_backend()
        native = getattr(_native, "ArmDevice", None)
        if (
            getattr(_native, "arm_pro_control_revision", 0) < 2
            or self._model_key not in protocol.native.models()
            or not all(
                callable(getattr(native, name, None))
                for name in (
                    "pro_snapshot",
                    "emergency_stop",
                    "is_software_stopped",
                    "pro_stop_pending",
                    "resume",
                )
            )
        ):
            raise StateError(
                "H75 Pro requires a matching linkerbot-transport wheel with "
                "native H75 Pro control revision 2 or later"
            )
        self._motion_timer = MotionTimer()
        self._lock = self._motion_timer._lock
        self._close_lock = threading.Lock()
        self._cleanup_reader = None
        self._snapshot_lock = threading.Lock()
        self._snapshot = ArmSnapshot(0, next(_generations))
        self._max_target_age_s = None
        self._last_move_l_plan = None
        self._side = side
        self._tcp_offset = (
            list(tcp_offset) if tcp_offset is not None else [0.0, 0.0, 0.0]
        )
        self._world_frame = world_frame
        self._kinematics: ArmKinetix | None = None
        try:
            routes, _, period = protocol.native.channel(self._model_key, side)
            self._motor_ids = tuple(can_id for can_id, _ in routes)
            self._device = NativeDevice(
                CANTransport(interface_name, interface_type),
                identity=f"arm:{self._model_key}:{side}",
                arm=True,
                send_period_s=period,
                fifo_capacity=256,
                join_timeout_s=2.0,
                standard_tx_ids=self._motor_ids,
            )
            session = self._device._open_native_session()
            self._reader = _native.ArmDevice(session, self._model_key, side)
            # Early revision-2 wheels supplied a fixture-specific J2 offset.
            # Normalize only that session's projection, never the drive zero.
            if motor_zero_turns is None and any(self._reader.calibration()[1]):
                motor_zero_turns = [0.0] * 7
            if motor_turns_per_joint_turn is not None or motor_zero_turns is not None:
                self.set_calibration(motor_turns_per_joint_turn, motor_zero_turns)
        except BaseException as error:
            if hasattr(self, "_device"):
                try:
                    self._device.close()
                except Exception:
                    logger.exception("H75 Pro session cleanup failed")
            _raise_mapped(error)

    @property
    def can_interface(self) -> CanInterface:
        return self._device.can_interface

    def _native_method(self, method: str):
        # The bound method retains the native device across a concurrent
        # close. Native admission rejects work on a disconnected device.
        reader = self._reader
        if reader is None:
            raise StateError("H75 Pro connection is closed")
        callback = getattr(reader, method, None)
        if callback is None:
            raise StateError(
                "H75 Pro control requires a matching full Transport SDK wheel"
            )
        return callback

    @staticmethod
    def _invoke(callback, *args):
        try:
            return callback(*args)
        except DeviceFaultError as error:
            raise CANError(
                str(error).replace("disable_checked", "disable()")
            ) from error
        except Exception as error:
            _raise_mapped(error)

    def _call(self, method: str, *args):
        # Never serialize stop/disable behind a blocking enable or read.
        return self._invoke(self._native_method(method), *args)

    def _control(self, method: str, *args):
        epoch = self._call("motion_epoch")
        self._call(method, *args, epoch)

    def _target_epoch(self):
        # Capture at the public entry point, before iterating user inputs or
        # loading a model. Only C++ may admit this epoch after a concurrent stop.
        epoch = self._call("motion_epoch")
        if self.is_software_stopped():
            raise StateError("Motion stopped; call resume() before new motion")
        return epoch

    def set_calibration(
        self,
        motor_turns_per_joint_turn: list[float] | None = None,
        motor_zero_turns: list[float] | None = None,
        *,
        timeout_s: float = 0.5,
    ) -> None:
        """Override signed ratios and/or motor zeros for this connection only."""
        if motor_turns_per_joint_turn is None and motor_zero_turns is None:
            raise ValidationError("Pass ratios, zero offsets or both")
        for values in (motor_turns_per_joint_turn, motor_zero_turns):
            if values is not None and (
                len(values) != 7 or any(isinstance(v, bool) for v in values)
            ):
                raise ValidationError(
                    "H75 Pro calibration requires seven numeric values per array"
                )
        with self._lock:
            if self.is_moving():
                raise StateError("Stop motion before changing calibration")
            self._call(
                "set_calibration",
                motor_turns_per_joint_turn,
                motor_zero_turns,
                timeout_s,
            )

    def get_motor_turns(self, timeout_s: float = 0.5) -> list[float]:
        """Read all seven raw IQ24 position registers."""
        return self._call("read_positions", False, timeout_s)

    def get_angles(self, timeout_s: float = 0.5) -> list[float]:
        """Read calibrated joint angles in radians."""
        return self._call("read_positions", True, timeout_s)

    def get_position_replies(self) -> tuple[bytes | None, ...]:
        """Read available 0A echoes without sending. Busy exchanges return cached data."""
        return tuple(
            None if status is None else bytes((0x0A, status))
            for status in self._call("target_replies")
        )

    def set_control_mode(
        self,
        mode: ControlMode | Literal["current"],
        *,
        timeout_s: float = 1.0,
    ) -> None:
        """Set PP, CSP or current mode and read it back while disabled."""
        if isinstance(mode, ControlMode) and mode in (ControlMode.PP, ControlMode.CSP):
            self._control("set_control_mode", mode.name, timeout_s)
        elif mode == "current":
            self._control("set_control_mode", "CURRENT", timeout_s)
        else:
            raise ValidationError("H75 Pro supports PP, CSP and 'current' modes")

    def enable(
        self, *, timeout_s: float = 2.0, mode: ControlMode = ControlMode.CSP
    ) -> None:
        """Hold all seven joints in CSP (default) or PP before brake release."""
        if mode is ControlMode.CSP:
            self._control("enable", timeout_s)
        elif mode is ControlMode.PP:
            self._control("enable_pp", timeout_s)
        else:
            raise ValidationError(
                "H75 Pro enable requires ControlMode.PP or ControlMode.CSP"
            )

    def reset_error(self, *, timeout_s: float = 1.0) -> None:
        """Reset and check all seven drive alarms without resuming motion."""
        self._control("reset_error", timeout_s)

    def calibrate_zero(
        self, *, timeout_s: float = 3.0, cancel_event: threading.Event | None = None
    ) -> None:
        """Set and save all seven drive zeros. Disable at mechanical zero first.

        The event cancels admission. Use emergency_stop() to interrupt an
        ongoing transaction; already-sent drive writes cannot be withdrawn.
        """
        epoch = self._call("motion_epoch")
        if cancel_event is not None and cancel_event.is_set():
            raise StateError("H75 Pro zero calibration cancelled before admission")
        self._call("calibrate_zero", timeout_s, epoch)

    def _set_profile(self, values, kind: str, timeout_s: float) -> None:
        epoch = self._call("motion_epoch")
        rates = list(values)
        if len(rates) != 7 or any(
            isinstance(rate, bool) or not isinstance(rate, (int, float))
            for rate in rates
        ):
            raise ValidationError("Expected seven numeric joint rates")
        self._call("set_profile", rates, kind, timeout_s, epoch)

    def set_velocities(
        self, velocities: list[float], *, timeout_s: float = 1.0
    ) -> None:
        """Set all seven drive-side PP speeds in rad/s."""
        self._set_profile(velocities, "velocity", timeout_s)

    def set_accelerations(
        self, accelerations: list[float], *, timeout_s: float = 1.0
    ) -> None:
        """Set both PP acceleration and deceleration in rad/s², as on H75."""
        self._set_profile(accelerations, "acceleration", timeout_s)

    def set_decelerations(
        self, decelerations: list[float], *, timeout_s: float = 1.0
    ) -> None:
        """Set only the PP deceleration of each joint in rad/s²."""
        self._set_profile(decelerations, "deceleration", timeout_s)

    def disable(self, *, timeout_s: float = 2.0) -> None:
        """Cancel motion, send all seven brake locks and confirm drive disable."""
        self._call("disable", timeout_s)

    def lock_brakes(self, *, timeout_s: float = 1.0) -> None:
        self._call("lock_brakes", timeout_s)

    def release_brakes(self, *, timeout_s: float = 1.5) -> None:
        self._control("release_brakes", timeout_s)

    def stop(self, *, timeout_s: float = 1.0) -> None:
        """Cancel the stream and hold fresh position if enabled and released."""
        self._call("stop", timeout_s)

    def emergency_stop(self) -> None:
        """Latch motion; request a brake lock if a full hold cannot be verified."""
        self._call("emergency_stop", 1.0)

    def is_software_stopped(self) -> bool:
        return self._call("is_software_stopped")

    def resume(self) -> None:
        """Reopen admission from fresh feedback, without writing or replaying targets."""
        if self.is_moving() and self.is_software_stopped():
            raise StateError("Motion worker is still active; wait for cleanup")
        try:
            self._native_method("resume")(1.0)
        except DeviceFaultError as exc:
            # As on the other arms, a failed resume precondition is a
            # StateError. Keep transport timeouts and I/O errors distinct.
            raise StateError(str(exc).replace("disable_checked", "disable()")) from exc
        except Exception as exc:
            _raise_mapped(exc)

    def get_enable_state(
        self, refresh: bool = True, timeout: float = 1.0
    ) -> ArmEnableState:
        if not isinstance(refresh, bool):
            raise ValidationError("refresh must be a bool")
        _validate_timeout(timeout)
        try:
            values = self._call("pro_enable_state", refresh, timeout)
            stopped = self.is_software_stopped()
            pending = self._call("pro_stop_pending")
        except (StateError, CANError, TimeoutError) as exc:
            connected = self._reader is not None
            reason = "enable_unconfirmed" if connected else "disconnected"
            return ArmEnableState(
                tuple(
                    JointEnableState(i, error=str(exc), motion_blocked_by=reason)
                    for i in self._motor_ids
                ),
                connected,
            )
        joints = []
        for motor_id, enabled, stamp, alarm, released, position_ready in values:
            joint = JointEnableState(motor_id, enabled, python_time(stamp))
            reason = (
                "faulted"
                if alarm
                else "stop_unconfirmed"
                if pending
                else "enable_unconfirmed"
                if not joint.is_fresh()
                else "disabled"
                if not enabled
                else "brake_release_unconfirmed"
                if not released
                else "position_unconfirmed"
                if not position_ready
                else "software_stopped"
                if stopped
                else None
            )
            joints.append(replace(joint, motion_blocked_by=reason))
        return ArmEnableState(tuple(joints), True)

    def is_moving(self) -> bool:
        return self._motion_timer.is_moving()

    def wait_motion_done(self) -> None:
        """Wait for stream cleanup and surface asynchronous motion failures."""
        self._motion_timer._wait_worker_done(report_error=True)

    @staticmethod
    def _profiles(velocity, acceleration, deceleration):
        # Copy asynchronous inputs. Defaults, expansion and retiming live in C++.
        profiles = []
        for value in (velocity, acceleration, deceleration):
            if value is None:
                profiles.append([])
                continue
            scalar = isinstance(value, (int, float))
            row = [value] if scalar else list(value)
            if (not scalar and len(row) != 7) or any(
                isinstance(v, bool)
                or not isinstance(v, (float, int))
                or not math.isfinite(v)
                or v <= 0
                for v in row
            ):
                raise ValidationError(
                    "Expected a positive finite rate or seven joint rates"
                )
            profiles.append(row)
        return profiles

    def _run_motion(self, action, blocking, *, target=None):
        # Reserve against set_joint_limits() and snapshot the same bounds
        # used for validation and native planning. Do not wait under _lock.
        model = self.get_kinematics()
        limits = None

        def reserve():
            nonlocal limits
            limits = model.get_joint_limits()
            if target is not None:
                protocol.checked(_native.arm_validate_target, target, limits)

        self._motion_timer._run_stream(
            lambda: action(limits), blocking=blocking, guard=reserve
        )

    def move_j(
        self,
        target_joints: list[float] | None = None,
        *,
        blocking: bool = True,
        max_velocity: float | list[float] | None = None,
        acceleration: float | list[float] | None = None,
        deceleration: float | list[float] | None = None,
        timeout_s: float = 45.0,
        target_angles: list[float] | None = None,
    ) -> None:
        """Move to seven joint angles (rad); nonblocking calls reserve this arm."""
        epoch = self._target_epoch()
        if target_joints is None:
            target_joints = target_angles
        elif target_angles is not None:
            raise ValidationError("Supply only one joint target")
        if target_joints is None or len(target_joints) != 7:
            raise ValidationError("H75 Pro MoveJ requires seven angles")
        target = list(target_joints)
        profiles = self._profiles(max_velocity, acceleration, deceleration)
        move = self._native_method("move_j")
        self._run_motion(
            lambda limits: self._invoke(
                move, target, limits, timeout_s, profiles, epoch
            ),
            blocking,
            target=target,
        )

    def move_p(
        self,
        target_pose: Pose,
        *,
        current_angles: list[float] | None = None,
        blocking: bool = True,
        max_velocity: float | list[float] | None = None,
        acceleration: float | list[float] | None = None,
        deceleration: float | list[float] | None = None,
        timeout_s: float = 45.0,
    ) -> None:
        """Plan an IK target and pass it to the same native joint trajectory."""
        epoch = self._target_epoch()
        profiles = self._profiles(max_velocity, acceleration, deceleration)
        pose = deepcopy(target_pose)
        start = None if current_angles is None else list(current_angles)
        move = self._native_method("move_j")

        def execute(limits):
            target = self.inverse_kinematics(pose, current_angles=start)
            self._invoke(move, target, limits, timeout_s, profiles, epoch)

        self._run_motion(execute, blocking)

    def home(self, *, blocking: bool = True) -> None:
        self.move_j([0.0] * 7, blocking=blocking)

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
        joint_max_velocity: float | list[float] | None = None,
        joint_acceleration: float | list[float] | None = None,
        joint_deceleration: float | list[float] | None = None,
        timeout_s: float = 45.0,
    ) -> None:
        """Plan a Cartesian line with the same Cartesian and joint bounds as H75."""
        epoch = self._target_epoch()
        check_line_rates(
            max_velocity,
            max_angular_velocity,
            acceleration,
            angular_acceleration,
            strict=True,
        )
        if current_pose is not None and current_angles is None:
            raise ValueError(
                "current_angles must be provided when current_pose is specified."
            )
        profiles = self._profiles(
            joint_max_velocity, joint_acceleration, joint_deceleration
        )
        move = self._native_method("move_l")
        model = self.get_kinematics()
        chain = model._native_kinematics
        if chain is None:
            raise StateError(
                "H75 Pro MoveL requires the native seven-axis kinematic chain"
            )

        def execute(limits):
            self._last_move_l_plan = None
            self._last_move_l_plan = self._invoke(
                move,
                target_pose.to_list(),
                chain,
                limits,
                timeout_s,
                (
                    max_velocity,
                    acceleration,
                    max_angular_velocity,
                    angular_acceleration,
                ),
                profiles,
                None if current_pose is None else current_pose.to_list(),
                current_angles,
                epoch,
            )

        self._run_motion(execute, True)

    def get_last_move_l_plan(self) -> dict | None:
        return deepcopy(self._last_move_l_plan)

    def forward_kinematics(self, angles: list[float]) -> Pose:
        return self.get_kinematics().forward_kinematics(angles)

    def inverse_kinematics(
        self, pose: Pose, *, current_angles: list[float] | None = None
    ) -> list[float]:
        start = self.get_angles() if current_angles is None else current_angles
        return self.get_kinematics().inverse_kinematics(pose, current_angles=start)

    def get_joint_limits(self) -> list[tuple[float, float]]:
        return self.get_kinematics().get_joint_limits()

    def set_joint_limits(self, limits: list[tuple[float, float]]) -> None:
        with self._lock:
            if self.is_moving():
                raise StateError("Stop motion before changing joint limits")
            self.get_kinematics().set_joint_limits(limits)

    def get_pose(self) -> Pose:
        return self.forward_kinematics(self.get_angles())

    def read_feedback(self, timeout_s: float = 0.5) -> _MotorFeedback:
        """Actively obtain a complete motor sample in turns, normalized speed and A."""
        seq, at, turns, speeds, currents = self._call("read_feedback", timeout_s)
        return _MotorFeedback(seq, python_time(at), turns, speeds, currents)

    def _snapshot_after(self, after, timeout):
        until = _native.now() + timeout if timeout else None
        with self._snapshot_lock:
            reader = self._reader
            if reader is None:
                self._snapshot = self._snapshot._disconnected()
                return self._snapshot
            if self._snapshot.snapshot_sequence > after:
                after, until = self._snapshot.snapshot_sequence, None
        # A slow target or diagnostic must not consume a snapshot waiter's
        # budget. Never wait on native I/O with either Python lock held.
        remaining = max(0.0, until - _native.now()) if until is not None else 0
        sample = self._invoke(reader.pro_snapshot, after, remaining)
        with self._snapshot_lock:
            cached = self._snapshot
            if self._reader is not reader:
                self._snapshot = cached._disconnected()
            elif sample is not None and sample[0] > cached.snapshot_sequence:
                seq, at, angles, speeds, currents = sample
                self._snapshot = ArmSnapshot(
                    seq,
                    cached.connection_generation,
                    python_time(at),
                    angles,
                    speeds,
                    currents=currents,
                )
            return self._snapshot

    def get_snapshot(self) -> ArmSnapshot:
        """Read the latest complete joint sample without sending requests."""
        return self._snapshot_after(self._snapshot.snapshot_sequence, 0)

    def wait_for_snapshot(self, previous: ArmSnapshot, timeout: float) -> ArmSnapshot:
        _validate_snapshot_wait(previous, timeout)
        if previous.connection_generation != self._snapshot.connection_generation:
            return self.get_snapshot()
        return self._snapshot_after(previous.snapshot_sequence, timeout)

    def get_velocities(self) -> list[float]:
        return self._call("read_velocities", 0.5)

    def get_currents(self) -> list[float]:
        return self._call("read_currents", 0.5)

    def get_temperatures(self) -> list[float]:
        return self._call("read_temperatures", 0.5)

    def get_torques(self) -> list[float]:
        raise StateError(
            "H75 Pro torque conversion is unavailable; use get_currents() for amperes"
        )

    def _submit_angles(self, targets, *, latest, started, epoch):
        with self._lock:
            if self.is_moving():
                raise StateError("Cannot submit external targets during an SDK motion")
            if not targets or any(
                type(j) is not int or not 1 <= j <= 7 for j in targets
            ):
                raise ValidationError("Expected a nonempty mapping of J1 through J7")
            if any(
                isinstance(v, bool) or not isinstance(v, (int, float))
                for v in targets.values()
            ):
                raise ValidationError("Expected numeric joint angles")
            # Include Python admission and lazy URDF loading in the same
            # absolute budget as the C++ state checks and writer claim.
            age = self._max_target_age_s
            until = None if age is None else started + age
            self._call(
                "set_targets", targets, self.get_joint_limits(), latest, epoch, until
            )

    def set_angles(self, angles: list[float]) -> None:
        """Replace an unstarted full-arm position target."""
        started = _native.now()
        epoch = self._target_epoch()
        if len(angles) != 7:
            raise ValidationError("Expected seven joint angles")
        self._submit_angles(
            dict(enumerate(angles, 1)), latest=True, started=started, epoch=epoch
        )

    def set_joint_angles(self, angles: Mapping[int, float]) -> None:
        started = _native.now()
        epoch = self._target_epoch()
        if not isinstance(angles, Mapping):
            raise ValidationError("Expected a mapping of joint numbers to radians")
        self._submit_angles(dict(angles), latest=False, started=started, epoch=epoch)

    def set_motion_queue_policy(self, *, max_target_age_s=None):
        if max_target_age_s is not None and (
            isinstance(max_target_age_s, bool)
            or not isinstance(max_target_age_s, (float, int))
            or not math.isfinite(max_target_age_s)
            or max_target_age_s <= 0
        ):
            raise ValidationError(
                "max_target_age_s must be finite and positive or None"
            )
        with self._lock:
            self._call(
                "set_target_age",
                None if max_target_age_s is None else microseconds(max_target_age_s),
            )
            self._max_target_age_s = max_target_age_s

    def get_motion_health(self) -> MotionQueueHealth:
        with self._lock:
            accepted, dispatched, superseded, failed, expired, last, count = self._call(
                "target_health"
            )
            queue = replace(
                self._device.get_arbiter_health(),
                accepted=accepted,
                dispatched=dispatched,
                superseded=superseded,
                failed=failed,
                expired=expired,
            )
            age = self._max_target_age_s
        outcome, error, sent = None, None, 0
        if last is not None:
            status, *_, sent = last.result()
            if status in ("superseded", "dispatched"):
                outcome = SendOutcome(status)
            elif status != "pending":
                outcome = SendOutcome.FAILED
                error = status
                try:
                    last.raise_error()
                except Exception as exc:
                    error = str(exc)
        return MotionQueueHealth(queue, age, outcome, sent, count, error)

    def get_diagnostics(self, timeout_s: float = 0.5) -> tuple[_AxisDiagnostics, ...]:
        """Read enabled state, mode, temperatures, voltage, current scale and raw alarms."""
        return tuple(
            _AxisDiagnostics(*axis)
            for axis in self._call("read_diagnostics", timeout_s)
        )

    def start_polling(self, plan: PollingPlan) -> None:
        """Schedule read-only feedback and update the native cache in the background."""
        if not isinstance(plan, PollingPlan):
            raise TypeError("start_polling requires a PollingPlan")
        self._call(
            "start_polling", plan.joint_state_hz, plan.current_hz, plan.temperature_hz
        )

    def stop_polling(self) -> None:
        self._call("stop_polling")

    def get_kinematics(self) -> ArmKinetix:
        """Use the site-verified URDF for the selected side."""
        from linkerbot_arm.arm.kinetix import ArmKinetix

        with self._lock:
            if self._kinematics is None:
                self._kinematics = ArmKinetix.from_builtin(
                    self._model_key,
                    self._side,
                    tcp_offset=self._tcp_offset,
                    world_frame=self._world_frame,
                )
            return self._kinematics

    def close(self) -> None:
        timer = self._motion_timer
        if timer._is_worker_thread():
            raise StateError("Cannot close the arm from its own motion worker")
        with self._close_lock:
            # Invalidate pending work before waiting behind Python admission.
            # shutdown() also cancels an in-flight native transition.
            with self._snapshot_lock:
                if self._reader is not None:
                    self._cleanup_reader, self._reader = self._reader, None
                self._snapshot = self._snapshot._disconnected()
            reader = self._cleanup_reader
            failure = None
            try:
                if reader is not None:
                    reader.disconnect_snapshots()
                    self._invoke(reader.shutdown, 2.0)
                    self._cleanup_reader = None
            except BaseException as error:
                failure = error
            finally:
                with self._lock:
                    timer._closing = True
                # A worker may be in IK or still unwinding a cancelled native
                # stream. Never detach the transport until it is finished.
                _finish_cancelled_worker(timer)
                # wait_motion_done() can still observe an asynchronous failure
                # after close. Cleanup must not turn a failed move into success.
                if timer._worker_error is not None and isinstance(
                    timer._worker_error[0].__cause__, _native._ArmMotionStopped
                ):
                    timer._worker_error = None
                if reader is not None:
                    try:
                        self._invoke(reader.stop_polling)
                    except BaseException as error:
                        if failure is None:
                            failure = error
                if self._cleanup_reader is not None:
                    # The native owner still owes an unconfirmed stop. Keep
                    # its channel for close() only, never for public commands.
                    raise failure
                try:
                    self._invoke(self._device.close)
                except BaseException:
                    if failure is None:
                        raise
                    logger.exception(
                        "H75 Pro transport close also failed; close() can be retried"
                    )
            if failure is not None:
                raise failure

    def __enter__(self) -> H75Pro:
        return self

    def __exit__(self, exc_type, exc, traceback) -> bool:
        return exit_arm(self, exc)
