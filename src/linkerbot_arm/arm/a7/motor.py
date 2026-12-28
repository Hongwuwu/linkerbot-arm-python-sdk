import logging
import math
import threading
import time
from contextlib import nullcontext
from enum import IntEnum
from functools import partial

import can
from linkerbot_transport._native_tx import monotonic

from linkerbot_arm._transport import protocol
from linkerbot_arm._transport.can import ManagedCANDispatcher, subscribe_motor
from linkerbot_arm._transport.reception import feedback_received_at
from linkerbot_arm._transport.targets import (
    PreparedTarget,
    TargetQueueMixin,
    active_arm_cycle,
    active_feedback_slots,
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
    _MotorEnableFeedback,
)
from linkerbot_arm.exceptions import StateError, TimeoutError
from linkerbot_arm.feedback import JointFeedback
from linkerbot_arm.periodic import PeriodicTask, scheduler_for
from linkerbot_arm.relay import DataRelay

logger = logging.getLogger(__name__)
_REG = protocol.native.v1


class SensorType(IntEnum):
    """Sensor types that support background polling."""

    POSITION = _REG["position"]
    TORQUE = _REG["torque"]
    VELOCITY = _REG["velocity"]
    TEMPERATURE = _REG["temperature"]


class InternalSensorType(IntEnum):
    ENABLED = _REG["read_enabled"]
    CONTROL_VELOCITY = _REG["read_control_velocity"]
    ACCELERATION = _REG["read_acceleration"]
    POSITION_KP = _REG["read_position_kp"]
    VELOCITY_KP = _REG["read_velocity_kp"]
    VELOCITY_KI = _REG["read_velocity_ki"]
    HANDSHAKE = _REG["handshake"]
    R_VERSION = HANDSHAKE
    CONTROL_MODE = _REG["read_mode"]


_COMBINED_POLL = _REG["zero_current"]
_POSITION_REPLY = _REG["write_position"]
_ZERO_CURRENT_REFERENCE = protocol.v1_write(_COMBINED_POLL, 0.0)
_STARTUP_POLL_TIMEOUT_S = 0.1
_FEEDBACK_LOST_S = 0.5
_MOTION_SENSORS = (SensorType.POSITION, SensorType.VELOCITY, SensorType.TORQUE)


_CONTROL_MODE_MAP = {ControlMode[k]: v for k, v in protocol.native.modes("a7").items()}


def _legacy_field(previous, index, value, received):
    # Custom dispatchers and transports built without ArmState.
    return JointFeedback(
        value if index == 0 else previous.angle,
        value if index == 1 else previous.velocity,
        value if index == 2 else previous.torque,
        received if index == 0 else previous.angle_received_at,
        received if index == 1 else previous.velocity_received_at,
        received if index == 2 else previous.torque_received_at,
    )


def _publish_packed(motor, identifier, received, payload):
    data, sample = payload
    angle, velocity, torque = sample[:3]
    now = time.time()
    motor._angle = AngleState(angle=angle, timestamp=now)
    motor._velocity = VelocityState(velocity=velocity, timestamp=now)
    motor._torque = TorqueState(torque=torque, timestamp=now)
    motor._feedback = JointFeedback(
        angle, velocity, torque, received, received, received
    )
    motor._packed_received_at = received
    if (notify := motor._snapshot_received) is not None:
        notify(motor)
    if data[0] == _POSITION_REPLY:
        motor._control_reply_received_at = received
    else:
        with motor._read_relays_lock:
            relay = motor._read_relays.get(data[0])
        if relay is not None:
            relay.push(bytes(data[1:]))


class A7Motor(_MotorEnableFeedback):
    _position_modes = _CONTROL_MODE_MAP

    def __init__(self, id: int, dispatcher: CANMessageDispatcher) -> None:
        self._feedback = JointFeedback()
        self._snapshot_received = None
        # Packed position-command replies use the drive's configurable MIT
        # ranges, which can differ even between joints on the same arm.
        self._packed_ranges = None
        self._packed_received_at = None
        self._control_reply_received_at = None
        self._adaptive_hold_ready = False
        self._position_hold_mode = False
        self._id = id
        self._enable_query_lock = threading.Lock()
        self._init_enable_feedback()
        self._dispatcher = dispatcher
        self._standard_state = (
            dispatcher._standard_state
            if isinstance(dispatcher, ManagedCANDispatcher)
            else None
        )
        # Serialize lifecycle sends through their cache update. Receipt waiters
        # can wake in any order even though physical frames use one FIFO.
        self._lifecycle_lock = threading.Lock()

        # Sensor state (populated by polling)
        self._angle: AngleState
        self._velocity: VelocityState
        self._torque: TorqueState
        self._temperature: TemperatureState

        # Control state (read at init, updated on set)
        self._enabled: bool | None
        self._control_angle: AngleState
        self._control_velocity: VelocityState
        self._control_acceleration: AccelerationState
        self._position_kp: float
        self._velocity_kp: float
        self._velocity_ki: float

        # One DataRelay per read command byte
        self._read_relays: dict[int, DataRelay[bytes]] = {}
        self._read_relays_lock = threading.Lock()

        # Polling
        self._poll_threads: list[threading.Thread] = []
        self._stop_event = threading.Event()

        subscribe_motor(
            dispatcher, self._on_message, id, feedback=partial(_publish_packed, self)
        )

    @property
    def angle(self) -> AngleState:
        return self._angle

    @property
    def velocity(self) -> VelocityState:
        return self._velocity

    @property
    def torque(self) -> TorqueState:
        return self._torque

    @property
    def temperature(self) -> TemperatureState:
        return self._temperature

    @property
    def control_angle(self) -> AngleState:
        return self._control_angle

    @property
    def control_velocity(self) -> VelocityState:
        return self._control_velocity

    @property
    def control_acceleration(self) -> AccelerationState:
        return self._control_acceleration

    @property
    def enabled(self) -> bool:
        if self._enabled is None:
            raise StateError(f"Motor {self._id} enable state is unknown")
        return self._enabled

    @property
    def position_kp(self) -> float:
        return self._position_kp

    @property
    def velocity_kp(self) -> float:
        return self._velocity_kp

    @property
    def velocity_ki(self) -> float:
        return self._velocity_ki

    def _send(self, data: bytes) -> None:
        msg = can.Message(
            arbitration_id=self._id,
            data=data,
            is_extended_id=False,
        )
        self._dispatcher.send(msg)

    def _send_checked(self, data: bytes) -> None:
        send_checked(
            self._dispatcher,
            can.Message(arbitration_id=self._id, data=data, is_extended_id=False),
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
        if cmd in (_COMBINED_POLL, _POSITION_REPLY):
            if len(msg.data) != 8 or self._packed_ranges is None:
                return
            data = msg.data
            received = feedback_received_at()
            if self._standard_state is not None:
                item = self._standard_state.consume(self._id, data, received)
                if item is None:
                    return
            else:
                item = protocol.native.v1_feedback(data, self._packed_ranges)
            _publish_packed(self, self._id, received, (data, item))
            return
        if cmd not in (
            InternalSensorType.HANDSHAKE,
            InternalSensorType.ENABLED,
            InternalSensorType.CONTROL_MODE,
        ):
            if len(msg.data) < 5:
                return
            motion = cmd in _MOTION_SENSORS
            if motion and self._standard_state is not None:
                item = self._standard_state.consume_fields(
                    self._id, msg.data, feedback_received_at()
                )
                if item is None:
                    return
                self._feedback = JointFeedback(*item)
                value = item[_MOTION_SENSORS.index(cmd)]
            else:
                value = protocol.read_float(msg.data[1:5])
                if motion:
                    self._feedback = _legacy_field(
                        self._feedback,
                        _MOTION_SENSORS.index(cmd),
                        value,
                        feedback_received_at(),
                    )
            finite = math.isfinite(value)
            if motion:
                # Publish invalidation before dropping a non-finite register reply.
                if (notify := self._snapshot_received) is not None:
                    notify(self)
                if finite:
                    # Getter state follows validated RX even when the poll
                    # waiter has expired or the scheduler hasn't run yet.
                    now = time.time()
                    if cmd == SensorType.POSITION:
                        self._angle = AngleState(angle=value, timestamp=now)
                    elif cmd == SensorType.VELOCITY:
                        self._velocity = VelocityState(velocity=value, timestamp=now)
                    else:
                        self._torque = TorqueState(torque=value, timestamp=now)
            if not finite:
                return
            if cmd == SensorType.TEMPERATURE:
                self._temperature = TemperatureState(
                    temperature=value, timestamp=time.time()
                )
        if cmd == InternalSensorType.ENABLED:
            self._publish_enable_feedback(
                JointEnableState(
                    self._id,
                    bool(msg.data[1]) if msg.data[1] in (0, 1) else None,
                    feedback_received_at(),
                    error=None if msg.data[1] in (0, 1) else "Invalid enable state",
                )
            )
        with self._read_relays_lock:
            relay = self._read_relays.get(cmd)
        if relay is not None:
            relay.push(bytes(msg.data[1:]))

    def _get_relay(self, cmd: int) -> DataRelay[bytes]:
        with self._read_relays_lock:
            relay = self._read_relays.get(cmd)
            if relay is None:
                relay = self._read_relays[cmd] = DataRelay()
            return relay

    def _read_register(self, cmd: int, timeout_s: float = 1.0) -> bytes:
        if cmd == InternalSensorType.CONTROL_MODE:
            observed = self._observe_scalar_state(cmd, timeout_s)
            if observed is not None:
                return observed[0]
        relay = self._get_relay(cmd)
        return relay.request(lambda: self._send(protocol.command(cmd)), timeout_s)

    def _read_register_float(self, cmd: int, timeout_s: float = 1.0) -> float:
        data = self._read_register(cmd, timeout_s)
        return protocol.read_float(data[:4])

    def _save_params(self) -> None:
        protocol.maintain(self, "a7", protocol.Maintenance.SAVE, self._send_checked)

    def _read_position_mode(self) -> int:
        return self._read_register(InternalSensorType.CONTROL_MODE, 0.1)[0]

    def set_control_mode(self, mode: ControlMode) -> None:
        mode_byte = _CONTROL_MODE_MAP[mode]
        dispatcher = self._dispatcher
        if not (
            isinstance(dispatcher, ManagedCANDispatcher)
            and dispatcher._write_scalar_mode(self._id, "a7", mode_byte)
        ):
            self._send_checked(protocol.command(_REG["write_mode"], mode_byte))
        self._position_hold_mode = mode == ControlMode.PP

    def _write_enable(self, enabled):
        dispatcher = self._dispatcher
        if not (
            isinstance(dispatcher, ManagedCANDispatcher)
            and dispatcher._write_drive_enable(self._id, "a7", enabled)
        ):
            self._send_checked(protocol.command(_REG["write_enabled"], int(enabled)))

    def _query_enable_state(self, timeout_s: float = 1.0) -> JointEnableState:
        return self._query_scalar_enable_state(InternalSensorType.ENABLED, timeout_s)

    def enable(self) -> None:
        with self._lifecycle_lock:
            lock = (
                self._dispatcher._target_lock
                if isinstance(self._dispatcher, TargetQueueMixin)
                else nullcontext()
            )
            with lock:
                self._adaptive_hold_ready = False
            with self._enable_command(True):
                self._write_enable(True)
            with lock:
                self._enabled = True
                self._adaptive_hold_ready = self._position_hold_mode

    def disable(self) -> None:
        with self._lifecycle_lock:
            lock = (
                self._dispatcher._target_lock
                if isinstance(self._dispatcher, TargetQueueMixin)
                else nullcontext()
            )
            with lock:
                # Pause admission before waiting for the FIFO stop frame. A
                # failed/late stop must not resume background target sends.
                self._adaptive_hold_ready = False
            with self._enable_command(False):
                self._write_enable(False)
            self._enabled = False

    def calibrate_zero(self) -> None:
        protocol.maintain(self, "a7", protocol.Maintenance.ZERO, self._send_checked)

    def reset_error(self) -> None:
        protocol.maintain(self, "a7", protocol.Maintenance.RESET, self._send_checked)

    def set_angle(self, angle: float) -> None:
        submit_targets((self._prepare_angle(angle),), enforce_age=False)

    def _prepare_angle(self, angle: float) -> PreparedTarget:
        message = can.Message(
            arbitration_id=self._id,
            is_extended_id=False,
            data=protocol.v1_write(_REG["write_position"], angle),
        )
        return PreparedTarget(
            self,
            message,
            {
                "_control_angle": AngleState(angle=angle, timestamp=time.time()),
            },
        )

    def set_velocity(self, velocity: float) -> None:
        self._send_checked(protocol.v1_write(_REG["write_velocity"], velocity))
        self._control_velocity = VelocityState(velocity=velocity, timestamp=time.time())

    def set_acceleration(self, acceleration: float) -> None:
        self._send_checked(protocol.v1_write(_REG["write_acceleration"], acceleration))
        self._control_acceleration = AccelerationState(
            acceleration=acceleration, timestamp=time.time()
        )

    def set_deceleration(self, deceleration: float) -> None:
        self._send_checked(protocol.v1_write(_REG["write_deceleration"], deceleration))

    def set_velocity_kp(self, kp: float) -> None:
        self._send_checked(protocol.v1_write(_REG["write_velocity_kp"], kp))
        self._velocity_kp = kp

    def set_velocity_ki(self, ki: float) -> None:
        self._send_checked(protocol.v1_write(_REG["write_velocity_ki"], ki))
        self._velocity_ki = ki

    def set_position_kp(self, kp: float) -> None:
        self._send_checked(protocol.v1_write(_REG["write_position_kp"], kp))
        self._position_kp = kp

    def read_initial_state(self, timeout_s: float = 1.0) -> None:
        def read_enabled():
            enabled = self._query_enable_state(timeout_s).enabled
            if enabled is None:
                raise StateError(f"Motor {self._id} has no confirmed enable state")
            return enabled

        state = protocol.lifecycle.read_parameters(
            "a7",
            lambda cmd: self._read_register_float(cmd, timeout_s),
            read_enabled,
        )
        # The receive handler already published the latest measurements.
        self._enabled = bool(state["enabled"])
        self._apply_initial_state(state, time.time())
        self._read_packed_ranges(min(timeout_s, 0.02))

    def _apply_initial_state(self, state, now):
        self._control_angle = AngleState(angle=state["target"], timestamp=now)
        self._control_velocity = VelocityState(
            velocity=state["profile_velocity"], timestamp=now
        )
        self._control_acceleration = AccelerationState(
            acceleration=state["acceleration"], timestamp=now
        )
        self._position_kp = state["position_kp"]
        self._velocity_kp = state["velocity_kp"]
        self._velocity_ki = state["velocity_ki"]

    def _apply_scalar_startup(self, state, sample, ranges):
        now = time.time()
        self._apply_initial_state(state, now)
        angle, velocity, torque, enabled, at, status_at, _, temperature = sample
        self._angle = AngleState(angle=angle, timestamp=now)
        self._velocity = VelocityState(velocity=velocity, timestamp=now)
        self._torque = TorqueState(torque=torque, timestamp=now)
        self._temperature = TemperatureState(temperature=temperature, timestamp=now)
        self._enabled = enabled
        self._feedback = JointFeedback(
            angle,
            velocity,
            torque,
            angle_received_at=at[0],
            velocity_received_at=at[1],
            torque_received_at=at[2],
        )
        self._packed_ranges = tuple(ranges) if ranges is not None else None
        self._publish_enable_feedback(
            JointEnableState(
                self._id,
                enabled,
                status_at,
                error=None if enabled is not None else "Invalid enable state",
            )
        )

    def _read_packed_ranges(self, timeout_s: float) -> None:
        """Read optional firmware capability without assuming factory ranges.

        Explicit float-register polling can still be used without these ranges.
        Never write or persist drive parameters here.
        """
        self._packed_ranges = None
        if self._standard_state is not None:
            self._standard_state.set_ranges(
                self._dispatcher._axis_indices[self._id], None
            )
        try:
            ranges = protocol.lifecycle.read_ranges(
                lambda cmd: self._read_register_float(cmd, timeout_s)
            )
            if ranges is None:
                return
        except TimeoutError:
            return
        if self._standard_state is not None:
            self._standard_state.set_ranges(
                self._dispatcher._axis_indices[self._id], ranges
            )
        self._packed_ranges = tuple(ranges)

    def has_initial_data(self) -> bool:
        return all(
            hasattr(self, a)
            for a in (
                "_angle",
                "_velocity",
                "_torque",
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

    def read_version(self, timeout_s: float = 1.0) -> dict[str, str]:
        """Read firmware and hardware versions for A7 and P7 J1–J5 as ``major.minor`` strings."""
        command = InternalSensorType.R_VERSION
        if isinstance(self._dispatcher, ManagedCANDispatcher) and timeout_s != 0:
            data = self._dispatcher._read_scalar_diagnostic(
                self._id, command, self._get_relay(command), timeout_s
            )
        else:
            data = self._read_register(command, timeout_s)
        if len(data) < 4:
            raise StateError(
                f"motor {self._id} R_VERSION reply too short ({len(data)} bytes)"
            )
        sw_major, sw_minor, hw_major, hw_minor = data[:4]
        return {
            "firmware_version": f"{sw_major}.{sw_minor}",
            "hardware_version": f"{hw_major}.{hw_minor}",
        }

    def check_alive(self, timeout_s: float = 0.02) -> bool:
        try:
            self._read_register(InternalSensorType.HANDSHAKE, timeout_s)
            return True
        except TimeoutError:
            return False

    def _probe_current_feedback(self) -> None:
        if self._packed_ranges is None:
            # The optional constructor probe uses a short reply timeout.
            # Give the required range reads the regular startup reply budget.
            self._read_packed_ranges(_STARTUP_POLL_TIMEOUT_S)
        if self._packed_ranges is None:
            raise StateError(f"Motor {self._id}: packed ranges required for 0x08")
        try:
            protocol.lifecycle.prepare_v1_poll(
                self._id,
                lambda cmd: self._read_register(cmd, _STARTUP_POLL_TIMEOUT_S)[0],
                lambda: self.set_control_mode(ControlMode.PP),
            )
        except protocol.lifecycle.StateError as error:
            raise StateError(str(error)) from error
        except TimeoutError as error:
            raise StateError(f"Motor {self._id}: could not verify PP mode") from error
        try:
            self._get_relay(_COMBINED_POLL).request(
                lambda: self._send_checked(_ZERO_CURRENT_REFERENCE),
                _STARTUP_POLL_TIMEOUT_S,
            )
        except TimeoutError as error:
            raise StateError(f"Motor {self._id}: no complete 0x08 feedback") from error

    def start_polling(self, intervals: dict[SensorType, float]) -> None:
        self._start_polling(intervals, None)

    def _start_combined_polling(self, intervals: dict[SensorType, float]) -> None:
        self._start_polling(intervals, intervals[SensorType.POSITION])

    def _start_polling(
        self, intervals: dict[SensorType, float], combined_interval_s: float | None
    ) -> None:
        tasks = []
        cycle = active_arm_cycle(self._dispatcher)
        slots = (
            active_feedback_slots(self._dispatcher)
            if combined_interval_s is not None
            else None
        )
        if cycle is not None:
            monitors = []
            if combined_interval_s is not None:
                self._probe_current_feedback()
                monitors.append(
                    (
                        self,
                        lambda m: m._packed_received_at,
                        "complete 0x08",
                        _FEEDBACK_LOST_S,
                    )
                )
            self._stop_event.clear()
            cycle.poll_drive(
                self, combined_interval_s, intervals, slots, monitors=monitors
            )
            return
        if combined_interval_s is not None:
            relay = self._get_relay(_COMBINED_POLL)
            warned = False

            message = can.Message(
                arbitration_id=self._id,
                data=_ZERO_CURRENT_REFERENCE,
                is_extended_id=False,
            )

            def begin_combined(notify, deadline=None):
                nonlocal warned
                received = self._packed_received_at
                if received is not None and monotonic() - received > _FEEDBACK_LOST_S:
                    if not warned:
                        logger.error("Motor %d lost complete 0x08 feedback", self._id)
                        warned = True
                else:
                    warned = False
                if deadline is None:
                    return self._begin_poll(
                        relay, _COMBINED_POLL, combined_interval_s, notify
                    )
                last_control = self._control_reply_received_at
                if (
                    not slots.scheduled(self)
                    and last_control is not None
                    and monotonic() - last_control < combined_interval_s
                ):
                    return None
                # The RX decoder accepts a valid combined reply independently
                # of a relay. A lost reply cannot consume the next axis slot.
                return self._dispatcher._submit_target_frames(
                    (message,), deadline_at_s=deadline
                )

            task = (
                slots.query_task(self, begin_combined)
                if slots is not None
                else PeriodicTask(combined_interval_s, begin_combined)
            )
            self._probe_current_feedback()
            tasks.append(task)
        self._stop_event.clear()
        epoch = time.monotonic()
        # Distinct measurement registers on one drive can contend for reply
        # processing. Spread them within their periods, and offset the seven
        # built-in joint IDs so their register reads do not arrive in bursts.
        phases = {
            SensorType.POSITION: 0.0,
            SensorType.VELOCITY: 1.0 / 3.0,
            SensorType.TORQUE: 2.0 / 3.0,
        }
        joint_index = self._id % 10 - 1
        joint_phase = joint_index / 21.0 if 0 <= joint_index < 7 else 0.0
        if combined_interval_s is not None and slots is None:
            tasks[0].next_due = epoch + combined_interval_s * (3.0 * joint_phase)
        for sensor_type, interval_s in intervals.items():
            if combined_interval_s is not None and sensor_type in phases:
                continue
            cmd = int(sensor_type)
            relay = self._get_relay(cmd)
            consume = (
                partial(self._consume_poll, sensor_type)
                if sensor_type == SensorType.TEMPERATURE
                else None
            )
            task = PeriodicTask(
                interval_s,
                lambda notify, relay=relay, cmd=cmd, interval_s=interval_s: (
                    self._begin_poll(relay, cmd, interval_s, notify)
                ),
                consume,
            )
            if sensor_type in phases:
                task.next_due = epoch + task.interval_s * (
                    phases[sensor_type] + joint_phase
                )
            tasks.append(task)
        scheduler_for(self._dispatcher).replace(self, tasks)

    def _begin_poll(self, relay, cmd, interval_s, notify, *, reuse_control=True):
        # A real control reply supplies all three measurements. Reuse it for
        # one feedback period, then read sensors without resending a target.
        if reuse_control and cmd in (
            SensorType.POSITION,
            SensorType.VELOCITY,
            SensorType.TORQUE,
            _COMBINED_POLL,
        ):
            received = self._control_reply_received_at
            if received is not None and monotonic() - received < interval_s:
                return None

        def send():
            message = can.Message(
                arbitration_id=self._id,
                data=_ZERO_CURRENT_REFERENCE
                if cmd == _COMBINED_POLL
                else protocol.command(cmd),
                is_extended_id=False,
            )
            submit = getattr(self._dispatcher, "_submit_target_frames", None)
            if submit is not None:
                return submit((message,))
            return self._dispatcher.send(message)

        return relay.try_request(send, notify)

    def stop_polling(self) -> None:
        self._stop_event.set()
        if (cycle := active_arm_cycle(self._dispatcher)) is not None:
            cycle.remove(self)
            return
        scheduler = getattr(self._dispatcher, "_arm_periodic_scheduler", None)
        if scheduler is not None:
            scheduler.remove(self)

    def _consume_poll(self, sensor_type: SensorType, data: bytes) -> None:
        received_attr = {
            SensorType.POSITION: "angle_received_at",
            SensorType.VELOCITY: "velocity_received_at",
            SensorType.TORQUE: "torque_received_at",
        }.get(sensor_type)
        if (
            received_attr is not None
            and self._packed_received_at is not None
            and getattr(self._feedback, received_attr) == self._packed_received_at
        ):
            # The RX worker has already installed a newer complete sample.
            # Consuming an older pending query must not regress legacy getters.
            return
        value = protocol.read_float(data[:4])
        now = time.time()
        match sensor_type:
            case SensorType.POSITION:
                self._angle = AngleState(angle=value, timestamp=now)
            case SensorType.VELOCITY:
                self._velocity = VelocityState(velocity=value, timestamp=now)
            case SensorType.TORQUE:
                self._torque = TorqueState(torque=value, timestamp=now)
            case SensorType.TEMPERATURE:
                self._temperature = TemperatureState(temperature=value, timestamp=now)

    def _poll_sensor(self, sensor_type: SensorType, interval_s: float) -> None:
        """Legacy private loop; normal polling uses the shared scheduler."""
        relay = self._get_relay(int(sensor_type))
        while not self._stop_event.is_set():
            try:
                data = relay.request(
                    lambda: self._send(protocol.command(int(sensor_type))), interval_s
                )
                self._consume_poll(sensor_type, data)
            except TimeoutError:
                pass
            except Exception:
                logger.exception(
                    "Poll error for %s on motor %d", sensor_type.name, self._id
                )
            self._stop_event.wait(interval_s)
