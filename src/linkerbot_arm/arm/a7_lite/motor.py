import math
import threading
import time
from enum import Enum

import can
from linkerbot_transport._native_tx import monotonic

from linkerbot_arm._transport import protocol
from linkerbot_arm._transport.can import ManagedCANDispatcher, subscribe_motor
from linkerbot_arm._transport.reception import feedback_received_at
from linkerbot_arm._transport.targets import (
    PreparedTarget,
    send_checked,
    submit_targets,
)
from linkerbot_arm.arm.common import ControlMode
from linkerbot_arm.arm.common.model import (
    AccelerationState,
    AngleState,
    TemperatureState,
    TorqueState,
    VelocityState,
)
from linkerbot_arm.comm import CANMessageDispatcher
from linkerbot_arm.enable_state import (
    JointEnableState,
    _enable_wait_lock,
    _MotorEnableFeedback,
)
from linkerbot_arm.exceptions import StateError
from linkerbot_arm.exceptions import TimeoutError as ArmTimeoutError
from linkerbot_arm.feedback import JointFeedback
from linkerbot_arm.relay import DataRelay

_REG = protocol.native.lite
_MASTER_ID = _REG["master_id"]
_REPORT_OFF = protocol.lite_command(_REG["report_off"])
_APP_CODE_VERSION_INDEX = _REG["version"]


class CommType(int, Enum):
    Type1 = 0x01  # MIT / 运控 control command
    Type2 = 0x02
    Type3 = 0x03
    Type4 = 0x04
    Type6 = 0x06
    Type17 = 0x11
    Type18 = 0x12
    Type21 = 0x15
    Type22 = 0x16
    Type24 = 0x18


def float_to_uint(x: float, x_min: float, x_max: float, bits: int) -> int:
    """Quantize ``x`` into an unsigned integer in ``[0, 2**bits - 1]``.

    Matches the A7 Lite protocol manual ``float_to_uint`` helper used for MIT packing.
    """
    if x_max == x_min:
        raise ZeroDivisionError("float division by zero")
    return int(
        protocol.checked(
            protocol.native.lite_quantize, x, x_min, x_max, (1 << bits) - 1
        )
    )


def _position_target(motor, angle, identifier, data):
    return PreparedTarget(
        motor,
        can.Message(arbitration_id=identifier, is_extended_id=True, data=data),
        {"_control_angle": AngleState(angle=angle, timestamp=time.time())},
    )


def _begin_drive_query(motor):
    after = monotonic()
    previous = motor._drive_status
    dispatcher = motor._dispatcher
    if motor._lite_state is not None and motor._id << 8 in dispatcher._axis_indices:
        return after, previous, dispatcher._begin_lite_status(motor._id)
    sent = motor._send_checked(CommType.Type24, _REPORT_OFF)
    if sent is not None and sent.claimed_at_s is not None:
        after = max(after, sent.claimed_at_s)
    return after, previous, None


def _finish_drive_query(motor, query, timeout_s):
    after, previous, probe = query
    if probe is not None:
        deadline = monotonic() + timeout_s
        try:
            after = motor._dispatcher._finish_lite_status(probe, timeout_s)
        except ArmTimeoutError as error:
            raise ArmTimeoutError(
                f"Motor {motor._id} drive state read timed out"
            ) from error
        timeout_s = max(0, deadline - monotonic())

    def current():
        sample = motor._drive_status
        # A new report can share a timestamp with the cached report.
        if sample is not None and sample is not previous and sample[0] >= after:
            _, state, fault = sample
            if state not in (0, 2):
                raise StateError(
                    f"Motor {motor._id} drive state {state} is not stopped or enabled"
                )
            return state == 2, fault

    result = motor._wait_status(timeout_s, current)
    if result is None:
        raise ArmTimeoutError(f"Motor {motor._id} drive state read timed out")
    return result


def _check_drive_query(motor, query, timeout, enabled, fault_free, last):
    try:
        if query is None:
            actual, fault = motor._query_drive_state()
        else:
            actual, fault = _finish_drive_query(motor, query, timeout)
    except ArmTimeoutError:
        if not last:
            return False
        raise
    if actual == enabled and (not fault_free or not fault):
        return True
    if not last:
        return False
    expected = "enabled" if enabled else "stopped"
    raise StateError(
        f"Motor {motor._id} did not confirm {expected} (fault 0x{fault:02X})"
    )


class A7liteMotor(_MotorEnableFeedback):
    _CONTROL_MODE_MAP = {
        ControlMode[k]: v for k, v in protocol.native.modes("a7_lite").items()
    }

    def __init__(self, id: int, dispatcher: CANMessageDispatcher) -> None:
        protocol.require_lite_codec()
        self._feedback = JointFeedback()
        self._snapshot_received = None
        self._type2_sample: tuple[int, float | None] = (0, None)
        self._drive_status: tuple[float, int, int] | None = None
        self._enabled: bool | None = None
        self._fault_code: int | None = None
        self._id = id
        self._enable_query_lock = threading.Lock()
        self._init_enable_feedback()
        self._dispatcher = dispatcher
        self._lite_state = (
            getattr(dispatcher, "_lite_state", None)
            if isinstance(dispatcher, ManagedCANDispatcher)
            else None
        )
        self._angle: AngleState
        self._control_angle: AngleState
        self._velocity: VelocityState
        self._control_velocity: VelocityState
        self._control_acceleration: AccelerationState
        self._torque: TorqueState
        self._temperature: TemperatureState
        self._loc_kp: float
        self._speed_kp: float
        self._speed_ki: float
        self._speed_filt_gain: float
        self._limit_spd: float
        self._mit_velocity: float | None = None
        self._mit_kp: float | None = None
        self._mit_kd: float | None = None
        self._read_relays: dict[int, DataRelay[bytes]] = {}
        self._read_relays_lock = threading.Lock()

        subscribe_motor(
            dispatcher,
            self._on_message,
            id,
            extended=True,
            feedback=self._apply_feedback,
        )

    @property
    def angle(self) -> AngleState:
        return self._angle

    @property
    def control_angle(self) -> AngleState:
        return self._control_angle

    @property
    def velocity(self) -> VelocityState:
        return self._velocity

    @property
    def control_velocity(self) -> VelocityState:
        return self._control_velocity

    @property
    def control_acceleration(self) -> AccelerationState:
        return self._control_acceleration

    @property
    def torque(self) -> TorqueState:
        return self._torque

    @property
    def temperature(self) -> TemperatureState:
        return self._temperature

    @property
    def loc_kp(self) -> float:
        return self._loc_kp

    @property
    def speed_kp(self) -> float:
        return self._speed_kp

    @property
    def speed_ki(self) -> float:
        return self._speed_ki

    @property
    def speed_filt_gain(self) -> float:
        return self._speed_filt_gain

    @property
    def limit_spd(self) -> float:
        return self._limit_spd

    @property
    def mit_velocity(self) -> float | None:
        """Last Type1 MIT desired velocity, or ``None`` if never commanded."""
        return self._mit_velocity

    @property
    def mit_kp(self) -> float | None:
        """Last Type1 MIT position gain, or ``None`` if never commanded."""
        return self._mit_kp

    @property
    def mit_kd(self) -> float | None:
        """Last Type1 MIT velocity gain, or ``None`` if never commanded."""
        return self._mit_kd

    def _generate_arbitration_id(self, comm_type: CommType) -> int:
        return protocol.native.lite_id(self._id, int(comm_type))

    def _send(self, comm_type: CommType, data: bytes) -> None:
        msg = can.Message(
            arbitration_id=self._generate_arbitration_id(comm_type),
            data=data,
            is_extended_id=True,
        )
        self._dispatcher.send(msg)

    def _send_checked(self, comm_type: CommType, data: bytes):
        return send_checked(
            self._dispatcher,
            can.Message(
                arbitration_id=self._generate_arbitration_id(comm_type),
                data=data,
                is_extended_id=True,
            ),
        )

    def set_control_mode(self, mode: ControlMode) -> None:
        self._write_register_u32(_REG["mode"], self._CONTROL_MODE_MAP[mode])

    def _read_run_mode(self) -> int:
        try:
            return self._read_register(_REG["mode"], timeout_s=0.1)[0]
        except TimeoutError as error:
            raise ArmTimeoutError(
                f"Motor {self._id} run_mode read timed out"
            ) from error

    def _query_drive_state(self, timeout_s: float = 0.1) -> tuple[bool, int]:
        """Read a new status using the same report-OFF request as polling."""
        return _finish_drive_query(self, _begin_drive_query(self), timeout_s)

    def _query_enable_state(self, timeout_s: float = 1.0) -> JointEnableState:
        # Observing enable must never change the active-report configuration.
        # Use a fresh report from the existing stream or wait for its next frame.
        def current():
            sample = self._enable_feedback
            if sample is not None:
                if sample.is_fresh():
                    return sample
                if sample.enabled is None and monotonic() - sample.received_at <= 0.5:
                    return sample

        sample = self._wait_status(timeout_s, current)
        if sample is None:
            raise ArmTimeoutError(f"Motor {self._id} has no current enable report")
        return sample

    def _query_enable_after_command(self, timeout_s: float) -> JointEnableState:
        with _enable_wait_lock(self._enable_query_lock):
            after = monotonic()
            previous = self._enable_feedback
            self._query_drive_state(timeout_s)
            sample = self._enable_feedback
            if sample is None or sample is previous or sample.received_at < after:
                raise StateError(f"Motor {self._id} has no fresh enable feedback")
            return sample

    def _confirm_drive_state(self, enabled: bool, *, fault_free: bool = False) -> None:
        # Type2 frames aren't tagged with their originating request. If a
        # queued poll observed the transition too early, re-read once without
        # repeating the actuator command.
        for last in (False, True):
            if _check_drive_query(self, None, 0.1, enabled, fault_free, last):
                return

    def enable(self) -> None:
        with self._enable_command(True):
            self._write_enable(True)

    def disable(self) -> None:
        with self._enable_command(False):
            self._write_enable(False)
        self._enabled = False

    def _write_enable(self, enabled):
        dispatcher = self._dispatcher
        if self._lite_state is not None and self._id << 8 in dispatcher._axis_indices:
            dispatcher._write_lite_enable(self._id, enabled)
        else:
            kind = CommType.Type3 if enabled else CommType.Type4
            self._send_checked(kind, protocol.lite_command(int(kind)))

    def calibrate_zero(self) -> None:
        protocol.maintain(self, "a7_lite", protocol.Maintenance.ZERO)

    def reset_error(self) -> None:
        with self._enable_command(False):
            protocol.maintain(self, "a7_lite", protocol.Maintenance.RESET)

    def set_angle(self, angle: float) -> None:
        submit_targets((self._prepare_angle(angle),), enforce_age=False)

    def _prepare_angle(self, angle: float) -> PreparedTarget:
        return _position_target(
            self,
            angle,
            self._generate_arbitration_id(CommType.Type18),
            protocol.lite_register(_REG["position"], protocol.float_word(angle)),
        )

    def set_limit_spd(self, limit_spd: float) -> None:
        """CSP velocity limit (``0x7017``), rad/s."""
        self._write_register_float(_REG["velocity_limit"], limit_spd)
        self._limit_spd = limit_spd

    def set_velocity(self, velocity: float) -> None:
        self._write_register_float(_REG["profile_velocity"], velocity)
        self._control_velocity = VelocityState(velocity=velocity, timestamp=time.time())

    def set_acceleration(self, acceleration: float) -> None:
        self._write_register_float(_REG["profile_acceleration"], acceleration)
        self._control_acceleration = AccelerationState(
            acceleration=acceleration, timestamp=time.time()
        )

    def set_mit(
        self,
        position: float,
        velocity: float,
        kp: float,
        kd: float,
        torque: float = 0.0,
    ) -> None:
        """Send one A7 Lite extended-frame MIT / 运控 command (comm type 1).

        Control law: ``t_ref = kd*(v_des-v) + kp*(p_des-p) + t_ff``.

        Torque feed-forward is packed into CAN ID bits 23..8; ``p/v/kp/kd``
        occupy the 8-byte data field (big-endian uint16 each).
        """
        submit_targets(
            (self._prepare_mit(position, velocity, kp, kd, torque),), enforce_age=False
        )

    def _prepare_mit(self, position, velocity, kp, kd, torque=0.0) -> PreparedTarget:
        fields = (position, velocity, kp, kd, torque)
        if self._lite_state is None:
            arbitration_id, data = protocol.checked(
                protocol.native.mit, self._id, *fields
            )
        else:
            # Single-axis holds must use the same joint as the native batch,
            # even when a shifted ID coincides with another standard joint.
            axis = self._dispatcher._axis_for_drive(self._id, "a7lite", extended=True)
            if axis is None:
                raise StateError("Motor is not on this A7 Lite route")
            arbitration_id, data = protocol.checked(
                protocol.native.mit_axis, self._id, axis, fields
            )
        msg = can.Message(
            arbitration_id=arbitration_id,
            data=data,
            is_extended_id=True,
        )
        return PreparedTarget(
            self,
            msg,
            {
                "_control_angle": AngleState(angle=position, timestamp=time.time()),
                "_mit_velocity": velocity,
                "_mit_kp": kp,
                "_mit_kd": kd,
            },
        )

    def set_position_kp(self, kp: float) -> None:
        self._write_register_float(_REG["position_kp"], kp)
        self._loc_kp = kp

    def set_velocity_kp(self, kp: float) -> None:
        self._write_register_float(_REG["velocity_kp"], kp)
        self._speed_kp = kp

    def set_velicity_ki(self, ki: float) -> None:
        self._write_register_float(_REG["velocity_ki"], ki)
        self._speed_ki = ki

    def set_velocity_filt_gain(self, gain: float) -> None:
        self._write_register_float(_REG["velocity_filter"], gain)
        self._speed_filt_gain = gain

    def has_reporting_data(self) -> bool:
        return all(
            hasattr(self, attr)
            for attr in ("_angle", "_velocity", "_torque", "_temperature")
        )

    def start_reporting(self) -> None:
        dispatcher = self._dispatcher
        if not (
            isinstance(dispatcher, ManagedCANDispatcher)
            and dispatcher._write_lite_reporting(self._id)
        ):
            self._send_checked(CommType.Type24, protocol.lite_command(24, True))

    def _write_register(self, register: int, value: bytes) -> None:
        dispatcher = self._dispatcher
        if not (
            isinstance(dispatcher, ManagedCANDispatcher)
            and dispatcher._write_lite_register(self._id, register, value)
        ):
            self._send_checked(CommType.Type18, protocol.lite_register(register, value))

    def _write_register_float(self, register: int, value: float) -> None:
        self._write_register(register, protocol.float_word(value))

    def _write_register_u32(self, register: int, value: int) -> None:
        self._write_register(register, protocol.unsigned_word(value))

    def _read_register(self, register: int, timeout_s: float = 1.0) -> bytes:
        # One relay per address prevents a late reply to another register from
        # completing this read. Same-address reads retain DataRelay serialization.
        with self._read_relays_lock:
            relay = self._read_relays.get(register)
            if relay is None:
                relay = self._read_relays[register] = DataRelay()
        relay._validate_timeout(timeout_s)
        dispatcher = self._dispatcher
        if (
            self._lite_state is not None
            and self._id << 8 in dispatcher._axis_indices
            and 0 < timeout_s < threading.TIMEOUT_MAX
        ):
            with relay._request_ownership(timeout_s) as deadline:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise ArmTimeoutError("No data received within 0ms")
                return dispatcher._read_lite_register(
                    dispatcher._axis_indices[self._id << 8],
                    register,
                    remaining,
                )
        return relay.request(
            lambda: self._send(CommType.Type17, protocol.lite_register(register)),
            timeout_s,
        )

    def _read_register_float(self, register: int, timeout_s: float = 1.0) -> float:
        data = self._read_register(register, timeout_s)
        value = protocol.read_float(data)
        if not math.isfinite(value):
            raise StateError(
                f"Motor {self._id} returned non-finite register 0x{register:04x}"
            )
        return value

    def _save_params(self) -> None:
        protocol.maintain(self, "a7_lite", protocol.Maintenance.SAVE)

    def read_version(self, timeout_s: float = 1.0) -> dict[str, str | None]:
        """Read A7 Lite AppCodeVersion (Type17, index ``0x1003``) as ``a.b.c.d``."""
        data = self._read_register(_APP_CODE_VERSION_INDEX, timeout_s)
        if len(data) < 4:
            raise StateError(
                f"motor {self._id} AppCodeVersion reply too short ({len(data)} bytes)"
            )
        a, b, c, d = data[:4]
        return {
            "firmware_version": f"{a}.{b}.{c}.{d}",
            "hardware_version": None,
        }

    def check_alive(self, timeout_s: float = 0.02) -> bool:
        """Check if the motor responds on the CAN bus."""
        try:
            self._read_register(_REG["position"], timeout_s)
            return True
        except TimeoutError:
            return False

    def read_initial_state(self, timeout_s: float = 1.0) -> None:
        now = time.time()
        state = protocol.lifecycle.read_parameters(
            "a7_lite", lambda cmd: self._read_register_float(cmd, timeout_s)
        )
        self._apply_initial_state(state, now)

    def _apply_initial_state(self, state, now):
        self._control_angle = AngleState(angle=state["target"], timestamp=now)
        self._control_velocity = VelocityState(
            velocity=state["profile_velocity"], timestamp=now
        )
        self._control_acceleration = AccelerationState(
            acceleration=state["acceleration"], timestamp=now
        )
        self._loc_kp = state["position_kp"]
        self._speed_kp = state["velocity_kp"]
        self._speed_ki = state["velocity_ki"]
        self._speed_filt_gain = state["velocity_filter"]
        self._limit_spd = state["velocity_limit"]

    def _on_message(self, msg: can.Message) -> None:
        arb_id = msg.arbitration_id
        # Legacy/custom adapters can still broadcast to every motor.
        if ((arb_id >> 8) & 0xFF) != self._id:
            return
        if (
            not msg.is_extended_id
            or msg.is_remote_frame
            or msg.is_error_frame
            or msg.is_fd
            or not msg.is_rx
            or msg.bitrate_switch
            or msg.dlc != 8
            or len(msg.data) != 8
        ):
            return
        comm_type = (arb_id >> 24) & 0x1F

        if comm_type == CommType.Type17:
            reply = protocol.native.lite_reply(self._id, arb_id, msg.data)
            if reply is None:
                return
            register, value = reply
            with self._read_relays_lock:
                relay = self._read_relays.get(register)
            if relay is not None:
                relay.push(value)
            return

        received = feedback_received_at()
        if self._lite_state is not None:
            sample = self._lite_state.consume(arb_id, msg.data, received, msg.is_rx)
        else:
            sample = protocol.native.lite_feedback(
                arb_id, msg.data, received, self._type2_sample[0]
            )
        if sample is None:
            return
        self._apply_feedback(arb_id, received, sample)

    def _apply_feedback(self, arb_id, received, sample):
        state, fault, angle, velocity, torque, temperature, type2_count = sample
        now = time.time()
        self._angle = AngleState(angle=angle, timestamp=now)
        self._velocity = VelocityState(velocity=velocity, timestamp=now)
        self._torque = TorqueState(torque=torque, timestamp=now)
        self._temperature = TemperatureState(temperature=temperature, timestamp=now)
        # Publish one immutable frame after every component has been decoded.
        self._feedback = JointFeedback(
            angle=angle,
            velocity=velocity,
            torque=torque,
            angle_received_at=received,
            velocity_received_at=received,
            torque_received_at=received,
        )
        # A Type 24 report for another master carries measurements only.
        if (arb_id & 0xFF) == _MASTER_ID:
            self._enabled = state == 2
            self._fault_code = fault
            self._drive_status = (received, state, fault)
            if arb_id >> 24 == CommType.Type2:
                # Publish the sequence and receive time together for the poll worker.
                self._type2_sample = (type2_count, received)
            self._publish_enable_feedback(
                JointEnableState(
                    self._id,
                    state == 2 if state in (0, 2) else None,
                    received,
                    fault,
                    None if state in (0, 2) else f"Unsupported drive state {state}",
                )
            )
        if (notify := self._snapshot_received) is not None:
            notify(self)
