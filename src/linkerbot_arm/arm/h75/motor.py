"""H75 joint motor driver (CAN, IQ24 big-endian).

Public surface mirrors :class:`linkerbot_arm.arm.a7.motor.A7Motor` so the arm
class can loop over motors uniformly. Wire encoding follows the H75 protocol V1.02
manual (not A7's IEEE float little-endian firmware fork).
"""

from __future__ import annotations

import logging
import math
import threading
import time
from enum import IntEnum
from functools import partial

import can
from linkerbot_transport import DeviceStateError
from linkerbot_transport._native_tx import monotonic

from linkerbot_arm._transport import protocol
from linkerbot_arm._transport.can import ManagedCANDispatcher, subscribe_motor
from linkerbot_arm._transport.reception import feedback_received_at, reception_time
from linkerbot_arm._transport.targets import (
    PreparedTarget,
    active_arm_cycle,
    active_feedback_slots,
    send_checked,
    submit_targets,
)
from linkerbot_arm.arm.common import ControlMode
from linkerbot_arm.arm.common._diagnostics import describe_motor
from linkerbot_arm.arm.common.model import (
    AccelerationState,
    AngleState,
    TemperatureState,
    VelocityState,
)
from linkerbot_arm.arm.h75.iq24 import (
    DEFAULT_CURRENT_FULL_SCALE_A,
    DEFAULT_GEAR_RATIO,
    DEFAULT_RPM_FULL_SCALE,
    PROFILE_VELOCITY_SCALE,
    profile_accel_iq_to_joint_rad_s2,
)
from linkerbot_arm.comm import CANMessageDispatcher
from linkerbot_arm.enable_state import (
    JointEnableState,
    _check_enable,
    _MotorEnableFeedback,
)
from linkerbot_arm.exceptions import StateError, TimeoutError, ValidationError
from linkerbot_arm.feedback import JointFeedback
from linkerbot_arm.periodic import PeriodicTask, scheduler_for
from linkerbot_arm.relay import DataRelay, _wait_ready

from .model import CurrentState, H75MotorConfig

logger = logging.getLogger(__name__)
_REG = protocol.native.v1

# Placeholder current full-scale from H75 protocol examples until per-joint table.


class SensorType(IntEnum):
    """Sensor types that support background polling."""

    POSITION = _REG["position"]
    CURRENT = _REG["current"]
    VELOCITY = _REG["velocity"]
    TEMPERATURE = _REG["temperature"]


_SENSORS_BY_COMMAND = {int(sensor): sensor for sensor in SensorType}
_MOTION_SENSORS = (SensorType.POSITION, SensorType.VELOCITY, SensorType.CURRENT)
_COMBINED_QUERY = _REG["h75_motion"]
_COMBINED_PROBE_TIMEOUT_S = 0.05
_COMBINED_STALE_AFTER_S = 0.10


class InternalSensorType(IntEnum):
    ENABLED = _REG["read_enabled"]
    CONTROL_MODE = _REG["read_mode"]
    ACCELERATION = _REG["read_acceleration"]
    POSITION_KP = _REG["read_position_kp"]
    VELOCITY_KP = _REG["read_velocity_kp"]
    VELOCITY_KI = _REG["read_velocity_ki"]
    # H75 handshake / heartbeat. A7 uses 0x01 for version reads.
    HANDSHAKE = _REG["h75_handshake"]
    SERIAL_NUMBER = _REG["h75_serial"]


_CONTROL_MODE_MAP = {ControlMode[k]: v for k, v in protocol.native.modes("h75").items()}


def _receive_combined(motor, identifier, received, data):
    # A capability probe must wake its reader without seeding a motion snapshot.
    if motor._combined_active:
        with reception_time(received):
            motor._update_combined_feedback(data)
    with motor._relays_lock:
        relay = motor._read_relays.get(_COMBINED_QUERY)
    if relay is not None:
        relay.push(bytes(data[1:]))


class H75Motor(_MotorEnableFeedback):
    def __init__(
        self,
        id: int,
        dispatcher: CANMessageDispatcher,
        *,
        gear_ratio: float = DEFAULT_GEAR_RATIO,
        rpm_full_scale: float = DEFAULT_RPM_FULL_SCALE,
        current_full_scale_a: float = DEFAULT_CURRENT_FULL_SCALE_A,
        profile_velocity_scale: float = PROFILE_VELOCITY_SCALE,
    ) -> None:
        self.config = H75MotorConfig(
            gear_ratio, rpm_full_scale, current_full_scale_a, profile_velocity_scale
        )
        self._id = id
        self._enable_query_lock = threading.Lock()
        self._init_enable_feedback()
        self._dispatcher = dispatcher
        self._gear_ratio = gear_ratio
        self._rpm_full_scale = rpm_full_scale
        self._current_full_scale_a = current_full_scale_a
        self._profile_velocity_scale = profile_velocity_scale
        self._scale = protocol.native.H75Scale(
            gear_ratio, rpm_full_scale, current_full_scale_a, profile_velocity_scale
        )

        self._standard_state = (
            dispatcher._standard_state
            if isinstance(dispatcher, ManagedCANDispatcher)
            else None
        )
        if self._standard_state is not None:
            self._standard_state.set_scale(dispatcher._axis_indices[id], self._scale)

        self._angle: AngleState
        self._velocity: VelocityState
        self._current: CurrentState
        self._temperature: TemperatureState

        self._enabled: bool | None = None
        self._brake_release_revision: int | None = None
        self._disabled_revision = 0
        self._control_angle: AngleState
        self._control_velocity: VelocityState | None = None
        self._control_deceleration: AccelerationState | None = None
        self._control_acceleration: AccelerationState
        self._position_kp: float
        self._velocity_kp: float
        self._velocity_ki: float

        self._read_relays: dict[int, DataRelay[bytes]] = {}
        self._relays_lock = threading.Lock()
        self._parameter_lock = threading.RLock()
        self._stop_event = threading.Event()
        self._combined_active = False
        self._combined_received_at = None
        # Each pair is a measured value plus its host monotonic receive time.
        self._motion_feedback: dict[SensorType, tuple[float, float]] = {}
        self._snapshot_received = None

        subscribe_motor(
            dispatcher, self._on_message, id, feedback=partial(_receive_combined, self)
        )

    @property
    def gear_ratio(self) -> float:
        return self._gear_ratio

    @property
    def angle(self) -> AngleState:
        return self._angle

    @property
    def velocity(self) -> VelocityState:
        return self._velocity

    @property
    def current(self) -> CurrentState:
        return self._current

    @property
    def temperature(self) -> TemperatureState:
        return self._temperature

    @property
    def control_angle(self) -> AngleState:
        return self._control_angle

    @property
    def control_velocity(self) -> VelocityState:
        with self._parameter_lock:
            if self._control_velocity is None:
                raise StateError(
                    "H75 profile velocity unknown; call set_velocities() before motion"
                )
            return self._control_velocity

    @property
    def control_deceleration(self) -> AccelerationState:
        with self._parameter_lock:
            if self._control_deceleration is None:
                raise StateError(
                    "H75 profile deceleration unknown; call set_accelerations() or set_decelerations() before motion"
                )
            return self._control_deceleration

    @property
    def torque(self):
        raise StateError("H75 torque is unavailable; current feedback is in amperes")

    @property
    def control_acceleration(self) -> AccelerationState:
        with self._parameter_lock:
            return self._control_acceleration

    @property
    def enabled(self) -> bool:
        if self._enabled is None:
            raise StateError(
                f"{describe_motor(self._id)} enable state is unknown; read back or disable before continuing"
            )
        return self._enabled

    @property
    def position_kp(self) -> float:
        with self._parameter_lock:
            return self._position_kp

    @property
    def velocity_kp(self) -> float:
        with self._parameter_lock:
            return self._velocity_kp

    @property
    def velocity_ki(self) -> float:
        with self._parameter_lock:
            return self._velocity_ki

    def _send(self, data: bytes) -> None:
        msg = can.Message(
            arbitration_id=self._id,
            data=data,
            is_extended_id=False,
        )
        self._dispatcher.send(msg)

    def _send_checked(self, data: bytes, timeout_s: float = 1.0) -> None:
        _check_enable()
        sender = getattr(self._dispatcher, "_send_checked", None)
        if sender is None:
            raise StateError(
                "H75 lifecycle requires a dispatcher with checked-send support"
            )
        sender(
            can.Message(arbitration_id=self._id, data=data, is_extended_id=False),
            timeout_s=timeout_s,
        )

    def _query_enabled(self, timeout_s: float = 1.0) -> bool:
        """Read the drive without changing lifecycle state in the caller."""
        sample = self._query_enable_state(timeout_s)
        if sample.enabled is None:
            raise StateError(
                f"{describe_motor(self._id)} has no confirmed enable state"
            )
        return sample.enabled

    def _decode_enabled(self, data):
        value = data[0]
        if value not in (0, 1):
            raise StateError(
                f"{describe_motor(self._id)} returned invalid enable state {value}"
            )
        return bool(value)

    def _read_enabled(self, timeout_s: float = 1.0) -> bool:
        self._enabled = None
        enabled = self._query_enabled(timeout_s)
        self._enabled = enabled
        self._enable_pending = False
        return enabled

    def _read_control_mode(self, timeout_s: float = 1.0) -> ControlMode:
        raw = self._read_register(InternalSensorType.CONTROL_MODE, timeout_s)[0]
        for mode, value in _CONTROL_MODE_MAP.items():
            if value == raw:
                return mode
        raise StateError(
            f"{describe_motor(self._id)} reports unsupported mode 0x{raw:02X}"
        )

    def _on_message(self, msg: can.Message) -> None:
        if (
            msg.arbitration_id != self._id
            or msg.is_extended_id
            or msg.is_remote_frame
            or msg.is_error_frame
            or msg.is_fd
            or not msg.is_rx
            or msg.bitrate_switch
            or msg.dlc != len(msg.data)
            or not 2 <= len(msg.data) <= 8
        ):
            return
        cmd = msg.data[0]
        if cmd == _COMBINED_QUERY:
            if len(msg.data) == 8:
                _receive_combined(self, self._id, feedback_received_at(), msg.data)
            return
        elif cmd == SensorType.TEMPERATURE:
            if len(msg.data) not in (2, 3, 5, 8):
                return
        elif (
            cmd
            not in (
                InternalSensorType.HANDSHAKE,
                InternalSensorType.ENABLED,
                InternalSensorType.CONTROL_MODE,
            )
            and len(msg.data) < 5
        ):
            return
        if cmd == InternalSensorType.ENABLED:
            received = feedback_received_at()
            if msg.data[1] != 1:
                # A status read may observe a drive disabled outside this SDK.
                # Don't acquire the motion lock from the CAN receive thread.
                self._disabled_revision += 1
            self._publish_enable_feedback(
                JointEnableState(
                    self._id,
                    bool(msg.data[1]) if msg.data[1] in (0, 1) else None,
                    received,
                    error=None if msg.data[1] in (0, 1) else "Invalid enable state",
                )
            )
        with self._relays_lock:
            relay = self._read_relays.get(cmd)
        sensor = _SENSORS_BY_COMMAND.get(cmd)
        if relay is not None or (
            sensor is not None and self._standard_state is not None
        ):
            data = bytes(msg.data[1:])
            if sensor is not None:
                # Native polling has no Python relay. Publish real measurements
                # before waking any synchronous reader of the same register.
                self._consume_poll(sensor, data)
            if relay is not None:
                relay.push(data)

    def _update_combined_feedback(self, data: bytes) -> None:
        # The signed 24-bit position field is Q16; both signed 16-bit
        # normalized fields are Q14. Use the existing per-joint scales.
        if self._standard_state is not None:
            sample = self._standard_state.consume(
                self._id, data, feedback_received_at()
            )
            if sample is None:
                return
            angle, velocity, current = sample[:3]
        else:
            angle, velocity, current = self._scale.feedback(data)
        now = time.time()
        self._angle = AngleState(angle=angle, timestamp=now)
        self._velocity = VelocityState(velocity=velocity, timestamp=now)
        self._current = CurrentState(current=current, timestamp=now)
        received = feedback_received_at()
        self._motion_feedback.update(
            {
                SensorType.POSITION: (self._angle.angle, received),
                SensorType.VELOCITY: (self._velocity.velocity, received),
                SensorType.CURRENT: (self._current.current, received),
            }
        )
        self._combined_received_at = received
        if (notify := self._snapshot_received) is not None:
            notify(self)

    def _snapshot_feedback(self) -> JointFeedback:
        samples = self._motion_feedback.copy()
        missing = (math.nan, None)
        angle, angle_time = samples.get(SensorType.POSITION, missing)
        velocity, velocity_time = samples.get(SensorType.VELOCITY, missing)
        current, current_time = samples.get(SensorType.CURRENT, missing)
        return JointFeedback(
            angle=angle,
            velocity=velocity,
            angle_received_at=angle_time,
            velocity_received_at=velocity_time,
            current=current,
            current_received_at=current_time,
        )

    def _fresh_position(self, *, max_age_s: float, complete: bool) -> float:
        samples = self._motion_feedback.copy()
        now = monotonic()
        fields = _MOTION_SENSORS if complete else (SensorType.POSITION,)
        for field in fields:
            sample = samples.get(field)
            if sample is None or (
                not math.isfinite(sample[0]) or not 0 <= now - sample[1] <= max_age_s
            ):
                raise StateError(
                    f"H75 motor {self._id} requires fresh {field.name.lower()} feedback"
                )
        return samples[SensorType.POSITION][0]

    def _get_relay(self, cmd: int) -> DataRelay[bytes]:
        with self._relays_lock:
            relay = self._read_relays.get(cmd)
            if relay is None:
                relay = self._read_relays[cmd] = DataRelay()
            return relay

    def _observe_scalar_state(self, opcode, timeout_s):
        try:
            return super()._observe_scalar_state(opcode, timeout_s)
        except TimeoutError as error:
            raise TimeoutError(
                f"{describe_motor(self._id)} register 0x{opcode:02X} read timed out ({timeout_s}s)"
            ) from error

    def _read_register(self, cmd: int, timeout_s: float = 1.0) -> bytes:
        if cmd in (InternalSensorType.CONTROL_MODE, SensorType.POSITION):
            observed = self._observe_scalar_state(cmd, timeout_s)
            if observed is not None:
                data, received, deadline = observed
                if cmd == SensorType.POSITION:
                    # The brake recovery caller immediately checks the
                    # measured cache, which is owned by the primary reader.
                    def published():
                        sample = self._motion_feedback.get(SensorType.POSITION)
                        return (
                            sample
                            if sample is not None and sample[1] >= received
                            else None
                        )

                    if (
                        self._wait_status(
                            max(0, deadline - time.monotonic()), published
                        )
                        is None
                    ):
                        raise TimeoutError(
                            f"{describe_motor(self._id)} register 0x{cmd:02X} read timed out ({timeout_s}s)"
                        )
                return data
        relay = self._get_relay(cmd)
        try:
            if (
                cmd == InternalSensorType.SERIAL_NUMBER
                and isinstance(self._dispatcher, ManagedCANDispatcher)
                and timeout_s != 0
            ):
                return self._dispatcher._read_scalar_diagnostic(
                    self._id, cmd, relay, timeout_s
                )
            return relay.request(lambda: self._send(protocol.command(cmd)), timeout_s)
        except TimeoutError as error:
            raise TimeoutError(
                f"{describe_motor(self._id)} register 0x{cmd:02X} read timed out ({timeout_s}s)"
            ) from error

    def _read_iq24(self, cmd: int, timeout_s: float = 1.0) -> float:
        data = self._read_register(cmd, timeout_s)
        return protocol.native.read_iq24(data[:4])

    def _decode_sensor(self, sensor_type: SensorType, data: bytes) -> float:
        return protocol.checked(self._scale.sensor, sensor_type, data)

    def _save_params(self) -> None:
        protocol.maintain(self, "h75", protocol.Maintenance.SAVE, self._send_checked)

    def set_control_mode(self, mode: ControlMode) -> None:
        if mode not in _CONTROL_MODE_MAP:
            raise ValidationError(
                "H75Motor only supports ControlMode.PP (0x06 S-curve) "
                f"and ControlMode.CSP (0x03 position); got {mode!r}"
            )
        mode_byte = _CONTROL_MODE_MAP[mode]
        dispatcher = self._dispatcher
        if not (
            isinstance(dispatcher, ManagedCANDispatcher)
            and dispatcher._write_scalar_mode(self._id, "h75", mode_byte)
        ):
            self._send_checked(protocol.command(_REG["write_mode"], int(mode_byte)))

    def _write_enable(self, enabled):
        dispatcher = self._dispatcher
        if not (
            isinstance(dispatcher, ManagedCANDispatcher)
            and dispatcher._write_drive_enable(self._id, "h75", enabled)
        ):
            self._send_checked(protocol.command(_REG["write_enabled"], int(enabled)))

    def _write_hold(self, payload):
        dispatcher = self._dispatcher
        if not (
            isinstance(dispatcher, ManagedCANDispatcher)
            and dispatcher._write_h75_hold(self._id, bytes(payload[1:]))
        ):
            self._send_checked(payload)

    def _query_enable_state(self, timeout_s: float = 1.0) -> JointEnableState:
        return self._query_scalar_enable_state(InternalSensorType.ENABLED, timeout_s)

    def _request_enable(self) -> None:
        with self._parameter_lock:
            self._enabled = None
            self._brake_release_revision = None
            with self._enable_command(True):
                self._write_enable(True)

    def enable(self) -> None:
        self._request_enable()
        if not self._read_enabled():
            raise StateError(f"{describe_motor(self._id)} did not confirm enable")

    def disable(self) -> None:
        with self._parameter_lock:
            self._request_disable()
            self._confirm_disable()

    def _request_disable(self):
        with self._parameter_lock:
            self._enabled = None
            self._brake_release_revision = None
            with self._enable_command(False):
                self._write_enable(False)

    def _begin_disable_read(self, cleanup):
        # Share register ownership with single-axis reads without waiting for
        # a busy motor while the other queries are still being submitted.
        _check_enable()
        if not self._parameter_lock.acquire(blocking=False):
            return None
        cleanup.callback(self._parameter_lock.release)
        command = InternalSensorType.ENABLED
        relay = self._get_relay(command)
        dispatcher = self._dispatcher
        if (
            isinstance(dispatcher, ManagedCANDispatcher)
            and self._id in dispatcher._axis_indices
        ):
            try:
                cleanup.enter_context(relay._request_ownership(0))
            except TimeoutError:
                return None
            return dispatcher._begin_scalar_state(self._id, command)

        ready = threading.Event()
        after = monotonic()

        pending = relay.try_request(
            lambda: self._send(protocol.command(command)), ready.set
        )
        if pending is None:
            return None
        cleanup.callback(pending.cancel)
        return after, ready, pending

    def _confirm_disable(self, read=None, timeout_s=None):
        if timeout_s is None:  # Single-drive caller already holds the lock.
            enabled = self._read_enabled()
        elif read is None:
            # A concurrent user owned the register when this round began.
            until = time.monotonic() + timeout_s
            if not self._parameter_lock.acquire(timeout=timeout_s):
                raise TimeoutError(f"{describe_motor(self._id)} busy during disable")
            try:
                enabled = self._read_enabled(max(0.0, until - time.monotonic()))
            finally:
                self._parameter_lock.release()
        elif isinstance(read, tuple):
            after, ready, pending = read
            if not _wait_ready(ready, timeout_s) and not pending.done:
                raise TimeoutError(
                    f"{describe_motor(self._id)} register 0x2B read timed out"
                )
            enabled = self._decode_enabled(pending.result())
            sample = self._enable_feedback
            if (
                sample is None
                or sample.received_at < after
                or sample.enabled != enabled
            ):
                raise StateError(
                    f"{describe_motor(self._id)} has no confirmed post-stop feedback"
                )
            self._enabled = enabled
            self._enable_pending = False
        else:
            deadline = monotonic() + timeout_s
            try:
                data, received = self._dispatcher._finish_scalar_state(read, timeout_s)
            except TimeoutError as error:
                raise TimeoutError(
                    f"{describe_motor(self._id)} register 0x2B read timed out"
                ) from error
            enabled = self._decode_enabled(data)

            def current():
                sample = self._enable_feedback
                return (
                    sample
                    if sample is not None and sample.received_at >= received
                    else None
                )

            sample = current()
            if sample is None:
                sample = self._wait_status(max(0, deadline - monotonic()), current)
            if sample is None or sample.enabled != enabled:
                raise StateError(
                    f"{describe_motor(self._id)} has no confirmed post-stop feedback"
                )
            self._enabled = enabled
            self._enable_pending = False
        if enabled:
            raise StateError(f"{describe_motor(self._id)} did not confirm disable")

    @property
    def _brake_release_sent(self) -> bool:
        """Host send evidence only; the protocol has no brake position reply."""
        return self._brake_release_revision == self._disabled_revision

    def _write_brake(self, release):
        dispatcher = self._dispatcher
        if isinstance(dispatcher, ManagedCANDispatcher) and dispatcher._write_h75_brake(
            self._id, release
        ):
            return
        self._send_checked(protocol.command(_REG["brake"], int(release)))

    def release_brake(self) -> None:
        """Open brake (``0xF4 01``; H75 J1–J2 only)."""
        with self._parameter_lock:
            self._brake_release_revision = None
            revision = self._disabled_revision
            cycle = active_arm_cycle(self._dispatcher)
            if cycle is not None:
                cycle.driver.brake(self._id, None)
            try:
                self._write_brake(True)
                if cycle is not None:
                    cycle.driver.brake(self._id, True)
            except DeviceStateError as error:
                raise StateError(str(error)) from error
            # Invalidate on a disabled report during or after the send, even
            # when both events have the same host clock timestamp.
            self._brake_release_revision = revision

    def lock_brake(self) -> None:
        """Lock brake (``0xF4 00``; H75 J1–J2 only)."""
        with self._parameter_lock:
            self._brake_release_revision = None
            if (cycle := active_arm_cycle(self._dispatcher)) is not None:
                cycle.driver.brake(self._id, False)
            self._write_brake(False)

    def calibrate_zero(self) -> None:
        protocol.maintain(self, "h75", protocol.Maintenance.ZERO, self._send_checked)

    def reset_error(self) -> None:
        protocol.maintain(self, "h75", protocol.Maintenance.RESET, self._send_checked)

    def _encode_angle(self, angle: float) -> bytes:
        self._finite(angle, "angle")
        return protocol.checked(self._scale.position, angle)

    @staticmethod
    def _finite(value: float, name: str) -> None:
        if (
            isinstance(value, bool)
            or not isinstance(value, (float, int))
            or not math.isfinite(value)
        ):
            raise ValidationError(f"{name} must be a finite number")

    def _encode_profile(self, value: float, *, velocity: bool) -> tuple[bytes, float]:
        self._finite(value, "velocity" if velocity else "acceleration")
        maximum = self.config.max_velocity if velocity else self.config.max_acceleration
        minimum = 0.0 if velocity else 1e-4
        if not minimum <= value <= maximum:
            raise ValidationError(
                f"profile value {value} outside [{minimum}, {maximum}]"
            )
        return protocol.checked(self._scale.profile, value, velocity)

    def set_angle(self, angle: float) -> None:
        submit_targets((self._prepare_angle(angle),), enforce_age=False)

    def _prepare_angle(self, angle: float) -> PreparedTarget:
        message = can.Message(
            arbitration_id=self._id,
            is_extended_id=False,
            data=protocol.write(_REG["write_position"], self._encode_angle(angle)),
        )
        return PreparedTarget(
            self,
            message,
            {"_control_angle": AngleState(angle=angle, timestamp=time.time())},
        )

    def set_velocity(self, velocity: float) -> None:
        with self._parameter_lock:
            data, effective = self._encode_profile(velocity, velocity=True)
            self._write_parameter(_REG["write_velocity"], data)
            self._control_velocity = VelocityState(
                velocity=effective, timestamp=time.time()
            )

    def set_acceleration(self, acceleration: float) -> None:
        with self._parameter_lock:
            data, effective = self._encode_profile(acceleration, velocity=False)
            self._write_parameter(_REG["write_acceleration"], data)
            self._control_acceleration = AccelerationState(
                acceleration=effective, timestamp=time.time()
            )

    def set_deceleration(self, deceleration: float) -> None:
        with self._parameter_lock:
            data, effective = self._encode_profile(deceleration, velocity=False)
            self._write_parameter(_REG["write_deceleration"], data)
            self._control_deceleration = AccelerationState(
                acceleration=effective, timestamp=time.time()
            )

    def _encode_gain(self, value: float) -> bytes:
        self._finite(value, "gain")
        return protocol.checked(protocol.native.h75_gain, value)

    def _write_parameter(self, opcode: int, data: bytes) -> None:
        send_checked(
            self._dispatcher,
            can.Message(
                arbitration_id=self._id,
                data=protocol.write(opcode, data),
                is_extended_id=False,
            ),
        )

    def set_velocity_kp(self, kp: float) -> None:
        with self._parameter_lock:
            data = self._encode_gain(kp)
            self._write_parameter(_REG["write_velocity_kp"], data)
            self._velocity_kp = protocol.native.read_iq24(data)

    def set_velocity_ki(self, ki: float) -> None:
        with self._parameter_lock:
            data = self._encode_gain(ki)
            self._write_parameter(_REG["write_velocity_ki"], data)
            self._velocity_ki = protocol.native.read_iq24(data)

    def set_position_kp(self, kp: float) -> None:
        with self._parameter_lock:
            data = self._encode_gain(kp)
            self._write_parameter(_REG["write_position_kp"], data)
            self._position_kp = protocol.native.read_iq24(data)

    def read_initial_state(self, timeout_s: float = 1.0) -> None:
        def read(cmd):
            # The receive handler owns the measured cache and its host timestamp.
            if cmd in _SENSORS_BY_COMMAND:
                return self._decode_sensor(
                    _SENSORS_BY_COMMAND[cmd], self._read_register(cmd, timeout_s)
                )
            return self._read_iq24(cmd, timeout_s)

        state = protocol.lifecycle.read_parameters(
            "h75", read, lambda: self._read_enabled(timeout_s)
        )
        self._apply_initial_state(state, time.time())

    def _apply_initial_state(self, state, now):
        self._control_angle = AngleState(angle=self._angle.angle, timestamp=now)
        self._control_velocity = None
        self._control_deceleration = None
        self._control_acceleration = AccelerationState(
            acceleration=profile_accel_iq_to_joint_rad_s2(
                state["acceleration"], self._gear_ratio, self._rpm_full_scale
            ),
            timestamp=now,
        )
        self._position_kp = state["position_kp"]
        self._velocity_kp = state["velocity_kp"]
        self._velocity_ki = state["velocity_ki"]

    def _apply_scalar_startup(self, state, sample, ranges):
        angle, velocity, current, enabled, at, status_at, _, temperature = sample
        now = time.time()
        self._angle = AngleState(angle=angle, timestamp=now)
        self._velocity = VelocityState(velocity=velocity, timestamp=now)
        self._current = CurrentState(current=current, timestamp=now)
        self._temperature = TemperatureState(temperature=temperature, timestamp=now)
        self._motion_feedback.update(
            {
                SensorType.POSITION: (self._angle.angle, at[0]),
                SensorType.VELOCITY: (self._velocity.velocity, at[1]),
                SensorType.CURRENT: (self._current.current, at[2]),
            }
        )
        self._enabled = enabled
        if not enabled:
            self._disabled_revision += 1
        self._publish_enable_feedback(JointEnableState(self._id, enabled, status_at))
        self._apply_initial_state(state, now)

    def has_initial_data(self) -> bool:
        return all(
            hasattr(self, a)
            for a in (
                "_angle",
                "_velocity",
                "_current",
                "_temperature",
                "_enabled",
                "_control_angle",
                "_control_velocity",
                "_control_acceleration",
                "_position_kp",
                "_velocity_kp",
                "_velocity_ki",
            )
        )

    def read_serial_number(self, timeout_s: float = 1.0) -> str:
        """Read the six-byte H75 actuator serial number as uppercase hex."""
        data = self._read_register(InternalSensorType.SERIAL_NUMBER, timeout_s)
        if len(data) < 6:
            raise StateError(
                f"{describe_motor(self._id)} SERIAL_NUMBER reply too short "
                f"({len(data)} bytes)"
            )
        return data[:6].hex().upper()

    def check_alive(self, timeout_s: float = 0.02) -> bool:
        try:
            self._read_register(InternalSensorType.HANDSHAKE, timeout_s)
            return True
        except TimeoutError:
            return False

    def start_polling(
        self,
        intervals: dict[SensorType, float],
        *,
        combined_interval_s: float | None = None,
    ) -> None:
        self._combined_active = False
        tasks = []
        cycle = active_arm_cycle(self._dispatcher)
        slots = (
            active_feedback_slots(self._dispatcher)
            if combined_interval_s is not None
            else None
        )
        if combined_interval_s is not None:
            self._combined_received_at = None
            self._combined_active = True
            try:
                self._read_register(_COMBINED_QUERY, _COMBINED_PROBE_TIMEOUT_S)
            except BaseException as error:
                self._combined_active = False
                if isinstance(error, TimeoutError):
                    raise StateError(
                        f"H75 motor {self._id}: no complete 0x94 feedback"
                    ) from error
                raise
        if cycle is not None:
            monitors = (
                []
                if combined_interval_s is None
                else [
                    (
                        self,
                        lambda m: m._combined_received_at,
                        "0x94",
                        _COMBINED_STALE_AFTER_S,
                    )
                ]
            )
            self._stop_event.clear()
            cycle.poll_drive(
                self, combined_interval_s, intervals, slots, monitors=monitors
            )
            return
        # Separate a drive's three measurement requests within their periods.
        # Back-to-back IQ24 reads can lose replies even on a lightly loaded bus.
        phases = {
            SensorType.POSITION: 0.0,
            SensorType.VELOCITY: 1.0 / 3.0,
            SensorType.CURRENT: 2.0 / 3.0,
        }
        epoch = time.monotonic()
        joint_index = self._id % 10 - 1
        if combined_interval_s is not None:
            relay = self._get_relay(_COMBINED_QUERY)
            message = can.Message(
                arbitration_id=self._id,
                data=protocol.command(_COMBINED_QUERY),
                is_extended_id=False,
            )
            warned = False

            def begin_combined(notify, deadline=None):
                nonlocal warned
                if self._stop_event.is_set():
                    return None
                received = self._combined_received_at
                if received is not None and monotonic() - received > (
                    _COMBINED_STALE_AFTER_S
                ):
                    if not warned:
                        logger.error("H75 motor %d lost 0x94 feedback", self._id)
                        warned = True
                else:
                    warned = False
                if deadline is not None:
                    return self._dispatcher._submit_target_frames(
                        (message,), deadline_at_s=deadline
                    )
                return self._begin_poll(relay, _COMBINED_QUERY, notify)

            task = (
                slots.query_task(self, begin_combined)
                if slots is not None
                else PeriodicTask(combined_interval_s, begin_combined)
            )
            # All seven axes share a monotonic grid, even when their startup
            # probes finish in different rounds. Position writes do not consume
            # a query slot because they have no complete-state reply.
            epoch = time.monotonic() // task.interval_s * task.interval_s
            if slots is None:
                task.next_due = epoch + task.interval_s * max(0, joint_index) / 7
            tasks.append(task)
        for sensor_type, interval_s in intervals.items():
            sensor_type = SensorType(sensor_type)
            if combined_interval_s is not None and sensor_type in phases:
                # Use the current in 0x94 unless a higher independent rate
                # was requested. Position and velocity remain combined.
                if (
                    sensor_type != SensorType.CURRENT
                    or interval_s >= combined_interval_s
                ):
                    continue
            cmd = int(sensor_type)
            relay = self._get_relay(cmd)
            task = PeriodicTask(
                interval_s,
                lambda notify, relay=relay, cmd=cmd: self._begin_poll(
                    relay, cmd, notify
                ),
            )
            # Validate the interval before calculating its phase offset.
            # Spread the seven motors within each measurement's phase, as
            # well as the three measurements on each drive.
            phase = phases.get(sensor_type)
            if phase is None:
                task.next_due = epoch
            else:
                joint_phase = joint_index / 21.0 if 0 <= joint_index < 7 else 0.0
                task.next_due = epoch + task.interval_s * (phase + joint_phase)
            tasks.append(task)
        self._stop_event.clear()
        scheduler_for(self._dispatcher).replace(self, tasks)

    def _begin_poll(self, relay, cmd, notify):
        def send():
            message = can.Message(
                arbitration_id=self._id,
                data=protocol.command(cmd),
                is_extended_id=False,
            )
            submit = getattr(self._dispatcher, "_submit_target_frames", None)
            if submit is not None:
                # Preserve the actual FIFO send receipt, as for A7/P7 reads.
                # Queue waiting must not consume the drive's reply timeout.
                return submit((message,))
            return self._dispatcher.send(message)

        return relay.try_request(send, notify)

    def stop_polling(self) -> None:
        self._stop_event.set()
        self._combined_active = False
        if (cycle := active_arm_cycle(self._dispatcher)) is not None:
            cycle.remove(self)
            return
        scheduler = getattr(self._dispatcher, "_arm_periodic_scheduler", None)
        if scheduler is not None:
            scheduler.remove(self)

    def _consume_poll(self, sensor_type: SensorType, data: bytes) -> None:
        if self._standard_state is not None and sensor_type in _MOTION_SENSORS:
            sample = self._standard_state.consume(
                self._id, bytes([sensor_type]) + data, feedback_received_at()
            )
            if sample is None:
                return
            value = sample[_MOTION_SENSORS.index(sensor_type)]
        else:
            value = self._decode_sensor(sensor_type, data)
        now = time.time()
        if sensor_type in _MOTION_SENSORS:
            self._motion_feedback[sensor_type] = (value, feedback_received_at())
            if (notify := self._snapshot_received) is not None:
                notify(self)
        match sensor_type:
            case SensorType.POSITION:
                self._angle = AngleState(angle=value, timestamp=now)
                if self._status_waiters:
                    with self._enable_receiving_lock:
                        self._status_signal.notify()
            case SensorType.VELOCITY:
                self._velocity = VelocityState(velocity=value, timestamp=now)
            case SensorType.CURRENT:
                self._current = CurrentState(current=value, timestamp=now)
            case SensorType.TEMPERATURE:
                self._temperature = TemperatureState(temperature=value, timestamp=now)
