import functools
import math
import time
from typing import Literal

from linkerbot_transport import SendOutcome
from linkerbot_transport._native_tx import monotonic

from linkerbot_arm.feedback import ArmFeedback, read_feedback
from linkerbot_arm._transport import arm_dispatcher, close_arm, exit_arm, protocol
from linkerbot_arm._transport.targets import (
    ArmMotionQueueMixin,
    submit_position_targets,
    submit_targets,
)
from linkerbot_arm.arm.a7.motor import A7Motor, SensorType
from linkerbot_arm.arm.p7.consts import (
    MAX_ACCELERATION,
    MAX_VELOCITY,
    MIN_ACCELERATION,
    MIN_VELOCITY,
    MOVE_L_DEFAULT_ACCELERATION,
    MOVE_L_DEFAULT_ANGULAR_ACCELERATION,
    MOVE_L_DEFAULT_MAX_ANGULAR_VELOCITY,
    MOVE_L_DEFAULT_MAX_VELOCITY,
    NUM_JOINTS,
)
from linkerbot_arm.arm.p7.motor_v2 import MotorV2
from linkerbot_arm.arm.common import ControlMode, Pose, State
from linkerbot_arm.arm.common import _native_planning as native
from linkerbot_arm.arm.common._discovery import initialize_scalar
from linkerbot_arm.arm.common._joint_trajectory import plan_independent_joints
from linkerbot_arm.arm.common._lifecycle import disable_position, enable_position
from linkerbot_arm.arm.common._linear_trajectory import check_line_rates, line_start
from linkerbot_arm.arm.common._motion import (
    _point_target_interval,
    joint_duration,
    poses_close,
    position_targets,
    trapezoidal_duration,
    validate_target,
)
from linkerbot_arm.arm.common._stream import (
    _TargetDelay,
    plan_linear,
    stream_targets,
    write_owned_profile,
)
from linkerbot_arm.comm import CanInterface
from linkerbot_arm.exceptions import StateError, ValidationError
from linkerbot_arm.motion_timer import CancellableHomeMixin, MotionTimer
from linkerbot_arm.polling import (
    PollingPlan,
    _feedback_plan,
    _start_standard,
    _stop_standard,
)
from linkerbot_arm.snapshot import _ArmSnapshotMixin

# Joint-space waypoint streaming interval (matches A7's move_l interval).
# 10 ms = 100 Hz; chosen to fit within current CAN dispatcher send-interval
# headroom alongside the V1 motors' polling traffic. The shared trajectory
# executor stretches this period when submission or scheduling is delayed.


def _guard_not_moving(method):
    @functools.wraps(method)
    def wrapper(self: "P7", *args, **kwargs):
        if self.is_moving():
            raise StateError("Cannot start new motion while arm is moving.")
        return method(self, *args, **kwargs)

    return wrapper


def _guard_configuration(method):
    @functools.wraps(method)
    def wrapper(self, *args, **kwargs):
        with self._motion_timer._lock:
            self._require_target_connection()
            owned = self._motion_timer._is_worker_thread()
            if self.is_moving() and not owned:
                raise StateError("Cannot change P7 profiles during an SDK motion")
            result = method(self, *args, **kwargs)
            if not owned:
                self._reset_stream_target()
            return result

    return wrapper


class P7(ArmMotionQueueMixin, CancellableHomeMixin, _ArmSnapshotMixin):
    """7-DoF arm with two motor variants on a single CAN bus.

    J1–J5 reuse :class:`linkerbot_arm.arm.a7.motor.A7Motor` (CMD-byte
    protocol, drive-side Profile Position with trapezoidal trajectories).

    J6–J7 use :class:`linkerbot_arm.arm.p7.motor_v2.MotorV2` for P-T-M
    position tracking (drive-side PD and optional torque feedforward, with
    no drive-side trajectory generation). The arm API accepts position
    targets and can read drive-reported joint torque. It does not expose
    joint torque control or end-effector force control.
    Init idempotently writes Flash Control Mode ``0x02`` on those joints.

    To unify behaviour across the mixed motor types, the motion methods
    (:meth:`move_j` / :meth:`move_l`) raise per-joint velocity / acceleration
    limits to their maxima during streaming so the V1 motors' drive-side
    trapezoidal becomes a thin pass-through, then host-stream interpolated
    waypoints that both motor types track in lock-step.
    """

    _model_key = "p7"

    def __init__(
        self,
        side: Literal["left", "right"],
        interface_name: str,
        interface_type: str = "socketcan",
        tcp_offset: list[float] = [0.0, 0.0, 0.0],
        world_frame: Literal["urdf", "maestro"] = "urdf",
        apply_v2_current_loop_patch: bool | None = None,
    ) -> None:
        if side not in ("left", "right"):
            raise ValueError(f"side must be 'left' or 'right', got {side!r}")
        if world_frame not in ("urdf", "maestro"):
            raise ValueError(
                f"world_frame must be 'urdf' or 'maestro', got {world_frame!r}"
            )
        self._apply_v2_current_loop_patch = apply_v2_current_loop_patch
        with arm_dispatcher(
            self,
            self._model_key,
            side,
            interface_name,
            interface_type,
            defer_receive=True,
        ) as self._can_dispatcher:
            drives = {"a7": A7Motor, "p7": MotorV2}
            self._motors: list[A7Motor | MotorV2] = [
                drives[drive](mid, self._can_dispatcher)
                for mid, drive in protocol.native.joints(self._model_key, side)
            ]
            from linkerbot_arm.arm.kinetix import ArmKinetix

            self._kx: ArmKinetix = ArmKinetix.from_builtin(
                self._model_key, side, tcp_offset=tcp_offset, world_frame=world_frame
            )
            self._control_mode: ControlMode | None = None
            self._motion_timer = MotionTimer()
            self._stream_target_state = None
            self._closed: bool = False
            self._polling: bool = False

            def prepare_wrists():
                self._ensure_v2_ptm_mode()
                self._ensure_v2_current_loop_patch()

            initialize_scalar(self, prepare_wrists)

    def _ensure_v2_ptm_mode(self) -> None:
        """Ensure P-T-M on V2 joints before initial feedback and heartbeats."""
        for i in protocol.native.layout(self._model_key)["watchdog_axes"]:
            self._motors[i].ensure_ptm_mode()

    def _ensure_v2_current_loop_patch(self) -> None:
        """Optional temporary Id/Iq Flash patch; see ``v2_current_loop_patch``."""
        from linkerbot_arm.arm.p7 import v2_current_loop_patch as patch

        if not patch.is_enabled(self._apply_v2_current_loop_patch):
            return
        patch.apply_v2_current_loop_patch(self._motors)

    def _on_bus_error(self, error: Exception) -> None:
        self._bus_error = error
        self._closed = True

    @property
    def can_interface(self) -> CanInterface:
        """CAN interface this arm is bound to."""
        return self._can_dispatcher.can_interface

    def start_polling(self, plan: PollingPlan) -> None:
        """Start the requested polling and keep the idle wrist watchdog serviced."""
        with self._motion_timer._lock:
            feedback = _feedback_plan("P7", plan, self._model_key)
            self._require_target_connection()
            _start_standard(self, feedback, SensorType)

    def stop_polling(self) -> None:
        with self._motion_timer._lock:
            _stop_standard(self)

    def is_moving(self) -> bool:
        return self._motion_timer.is_moving()

    def wait_motion_done(self) -> None:
        self._motion_timer.wait_done()

    def set_control_mode(self, mode: ControlMode) -> None:
        with self._motion_timer._lock:
            if self.is_moving():
                raise StateError("Cannot change P7 control mode during an SDK motion")
            self._configure_position_drives(mode)

    def enable(self) -> None:
        with self._enable_scope():
            self._require_target_connection()
            if self.is_moving():
                raise StateError("Cannot enable P7 during an SDK motion")
            enable_position(self, self._reset_stream_target)

    def disable(self) -> None:
        disable_position(self, self._reset_stream_target)

    def reset_error(self) -> None:
        for motor in self._motors:
            motor.reset_error()

    def emergency_stop(self) -> None:
        """Latch admission, cancel queued targets and request a measured hold."""
        with self._software_stop():
            self._reset_stream_target()
            self._hold_position_drives()

    def set_angles(self, angles: list[float]) -> None:
        """Stream a seven-joint target in radians; replace any unstarted target."""
        with self._motion_timer._lock:
            self._require_direct_target()
            submit_position_targets(position_targets(self, angles))

    def _set_angles(self, angles: list[float], *, check_limits: bool = True) -> None:
        """Admit one position batch; external targets follow configured joint limits.

        The first external cycle seeds from measured positions without moving.
        Later cycles bound target velocity and acceleration using actual elapsed
        monotonic time and admit only one batch per call. This bounds the
        commanded trajectory, not measured motor velocity or physical arrival.
        Owned point trajectories preserve their planned waypoints and defer any
        admission that would exceed the captured profile at the actual interval.
        MoveL preserves its Cartesian path without this joint-space timing check.
        Rejected batches never advance the accepted state.
        """
        with self._motion_timer._lock:
            self._require_target_connection()
            if getattr(self._motion_timer, "_halted", False):
                raise StateError("Motion stopped; call resume() before new targets")
            validate_target(self, angles, check_limits=check_limits)
            owned = self._motion_timer._is_worker_thread()
            if owned:
                self._require_joints_ready()
            if self.is_moving() and not owned:
                raise StateError("Cannot stream external targets during an SDK motion")
            profile = getattr(self, "_point_target_profile", None) if owned else None
            if profile is not None:
                previous = self._stream_target_state
                now = time.perf_counter()
                elapsed = max(0.0, now - previous[2])
                interval = _point_target_interval(
                    previous[0], angles, previous[1], *profile, elapsed
                )
                if elapsed == 0 or interval > elapsed:
                    raise _TargetDelay(max(interval - elapsed, math.ulp(now)))
                state = (
                    list(angles),
                    [
                        (goal - start) / elapsed
                        for start, goal in zip(previous[0], angles)
                    ],
                    now,
                )
            else:
                state = None if owned else self._limit_stream_target(angles)
            accepted = angles if owned else state[0]
            receipt = submit_targets(
                position_targets(self, accepted, check_limits=check_limits),
                use_feedback_slot=not owned,
            )
            self._stream_target_state = state
            self._stream_target_receipt = None if owned else receipt

    def _require_target_connection(self) -> None:
        if getattr(self, "_closed", False) or (
            getattr(self, "_closing", False)
            and not self._motion_timer._is_worker_thread()
        ):
            raise StateError("P7 connection is closed or closing")

    def _reset_stream_target(self) -> None:
        self._stream_target_state = None
        self._stream_target_receipt = None

    def _limit_stream_target(self, target):
        now = monotonic()
        previous = getattr(self, "_stream_target_state", None)
        receipt = getattr(self, "_stream_target_receipt", None)
        if (
            receipt is not None
            and receipt.done()
            and receipt.outcome is not SendOutcome.DISPATCHED
        ):
            # An expired, cancelled or superseded send is not a measured
            # reference. Restart the ramp at the next real joint position.
            previous = None
        positions = self.get_angles() if previous is None else previous[0]
        speeds = self.get_control_velocities()
        accelerations = self.get_control_acceleration()
        # Validate feedback/counts and reject unusable limits before admission.
        self._move_duration(positions, target, speeds, accelerations)
        if previous is None:
            return (list(positions), [0.0] * NUM_JOINTS, now)
        elapsed = max(0.0, now - previous[2])
        if elapsed == 0:
            return (list(positions), list(previous[1]), previous[2])
        try:
            limited, velocities = native.limit_stream_target(
                positions, previous[1], target, speeds, accelerations, elapsed
            )
        except ValueError as error:
            raise StateError(str(error)) from error
        return limited, velocities, now

    @_guard_configuration
    def set_velocities(self, velocities: list[float]) -> None:
        if len(velocities) != len(self._motors):
            raise ValueError(
                f"Velocities count must be {NUM_JOINTS}, got {len(velocities)}"
            )
        for i, v in enumerate(velocities):
            if not (MIN_VELOCITY <= v <= MAX_VELOCITY):
                raise ValidationError(
                    f"Joint {i} velocity {v} out of range [{MIN_VELOCITY}, {MAX_VELOCITY}]"
                )
        if write_owned_profile(
            self, velocities, velocity=True, motor_types=(A7Motor, MotorV2)
        ):
            return
        for motor, velocity in zip(self._motors, velocities):
            motor.set_velocity(velocity)

    @_guard_configuration
    def set_accelerations(self, accelerations: list[float]) -> None:
        if len(accelerations) != len(self._motors):
            raise ValueError(
                f"Accelerations count must be {NUM_JOINTS}, got {len(accelerations)}"
            )
        for i, a in enumerate(accelerations):
            if not (MIN_ACCELERATION <= a <= MAX_ACCELERATION):
                raise ValidationError(
                    f"Joint {i} acceleration {a} out of range [{MIN_ACCELERATION}, {MAX_ACCELERATION}]"
                )
        if write_owned_profile(
            self, accelerations, velocity=False, motor_types=(A7Motor, MotorV2)
        ):
            return
        for motor, acceleration in zip(self._motors, accelerations):
            motor.set_acceleration(acceleration)
            motor.set_deceleration(acceleration)

    @_guard_configuration
    def set_decelerations(self, decelerations: list[float]) -> None:
        """Set V1 drive deceleration limits without changing acceleration.

        P7's V2 PTM joints do not have a drive-side deceleration setting; their
        ``set_deceleration`` implementation remains an intentional no-op.
        """
        if len(decelerations) != len(self._motors):
            raise ValueError(
                f"Decelerations count must be {NUM_JOINTS}, got {len(decelerations)}"
            )
        for i, deceleration in enumerate(decelerations):
            if not (MIN_ACCELERATION <= deceleration <= MAX_ACCELERATION):
                raise ValidationError(
                    f"Joint {i} deceleration {deceleration} out of range "
                    f"[{MIN_ACCELERATION}, {MAX_ACCELERATION}]"
                )
        for motor, deceleration in zip(self._motors, decelerations):
            motor.set_deceleration(deceleration)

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
        """Read cached joint torque reported by the drives, in N·m."""
        return [motor.torque.torque for motor in self._motors]

    def get_temperatures(self) -> list[float]:
        return [motor.temperature.temperature for motor in self._motors]

    def get_pose(self) -> Pose:
        return self._kx.forward_kinematics(self.get_angles())

    def home(self, *, blocking: bool = True) -> None:
        self.move_j([0.0] * NUM_JOINTS, blocking=blocking)

    @_guard_not_moving
    def move_j(
        self,
        target_joints: list[float],
        *,
        blocking: bool = True,
    ) -> None:
        # V2 joints require host interpolation; retain synchronous streaming
        # even when blocking=False, which only omits the final settling wait.
        with self._motion_timer._stream_scope(
            guard=self._require_joints_ready
        ) as active:
            if not active:
                return
            self._execute_joint_target(target_joints, blocking=blocking)

    def _execute_joint_target(self, target_joints, *, blocking=True):
        """Execute in an already owned stream scope (also used after IK)."""
        validate_target(self, target_joints)
        try:
            start = self.get_angles()
            speeds = self.get_control_velocities()
            accelerations = self.get_control_acceleration()
            duration = self._move_duration(start, target_joints, speeds, accelerations)
        except AttributeError as error:
            raise StateError(
                "Motion feedback or control parameters are unavailable"
            ) from error
        if self._motion_timer._wait_cancelled(0):
            return
        waypoints = plan_independent_joints(
            self._kx, start, target_joints, speeds, accelerations, duration
        )

        try:
            stream_targets(
                self,
                waypoints,
                max_velocity=MAX_VELOCITY,
                max_acceleration=MAX_ACCELERATION,
                settle=blocking,
                joint_profile=(start, speeds, accelerations),
            )
        finally:
            self._reset_stream_target()

    @_guard_not_moving
    def move_p(
        self,
        target_pose: Pose,
        *,
        current_angles: list[float] | None = None,
        blocking: bool = True,
    ) -> None:
        with self._motion_timer._stream_scope(
            guard=self._require_joints_ready
        ) as active:
            if not active:
                return
            angles = self.get_angles() if current_angles is None else current_angles
            target = self.inverse_kinematics(target_pose, current_angles=angles)
            if not self._motion_timer._wait_cancelled(0):
                self._execute_joint_target(target, blocking=blocking)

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
        check_line_rates(
            max_velocity, max_angular_velocity, acceleration, angular_acceleration
        )

        with self._motion_timer._stream_scope(
            guard=self._require_joints_ready
        ) as active:
            if not active:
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

    def set_position_kps(self, kps: list[float]) -> None:
        if len(kps) != len(self._motors):
            raise ValueError(f"KPS count must be {NUM_JOINTS}, got {len(kps)}")
        for motor, kp in zip(self._motors, kps):
            motor.set_position_kp(kp)

    def set_position_kds(self, kds: list[float]) -> None:
        """Cache P-T-M position Kd on MotorV2 joints; A7Motor entries are skipped."""
        if len(kds) != len(self._motors):
            raise ValueError(f"KDS count must be {NUM_JOINTS}, got {len(kds)}")
        for motor, kd in zip(self._motors, kds):
            if hasattr(motor, "set_position_kd"):
                motor.set_position_kd(kd)

    def set_velocity_kps(self, kps: list[float]) -> None:
        if len(kps) != len(self._motors):
            raise ValueError(f"KPS count must be {NUM_JOINTS}, got {len(kps)}")
        for motor, kp in zip(self._motors, kps):
            motor.set_velocity_kp(kp)

    def set_velocity_kis(self, kis: list[float]) -> None:
        if len(kis) != len(self._motors):
            raise ValueError(f"KIS count must be {NUM_JOINTS}, got {len(kis)}")
        for motor, ki in zip(self._motors, kis):
            motor.set_velocity_ki(ki)

    def calibrate_zero(self) -> None:
        self.reset_error()
        for motor in self._motors:
            motor.calibrate_zero()

    def forward_kinematics(self, angles: list[float]) -> Pose:
        return self._kx.forward_kinematics(angles)

    def inverse_kinematics(
        self,
        pose: Pose,
        *,
        current_angles: list[float] | None = None,
    ) -> list[float]:
        current_angles = (
            current_angles if current_angles is not None else self.get_angles()
        )
        return self._kx.inverse_kinematics(pose, current_angles=current_angles)

    def set_joint_limits(self, limits: list[tuple[float, float]]) -> None:
        self._kx.set_joint_limits(limits)

    def get_joint_limits(self) -> list[tuple[float, float]]:
        return self._kx.get_joint_limits()

    def close(self) -> None:
        """Release CAN resources; failures are raised and close may be retried."""
        close_arm(self)

    def __enter__(self) -> "P7":
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        return exit_arm(self, exc_val)

    @staticmethod
    def _poses_close(
        a: Pose, b: Pose, pos_tol: float = 1e-3, rot_tol: float = 1e-2
    ) -> bool:
        return poses_close(a, b, pos_tol, rot_tol)

    @staticmethod
    def _trapezoidal_duration(
        distance: float, speed: float, acceleration: float
    ) -> float:
        return trapezoidal_duration(distance, speed, acceleration)

    def _move_duration(
        self,
        current_angles: list[float],
        target_angles: list[float],
        control_speeds: list[float],
        control_accelerations: list[float],
    ) -> float:
        return joint_duration(
            current_angles, target_angles, control_speeds, control_accelerations
        )

    def save_params(self) -> None:
        for motor in self._motors:
            motor._save_params()
