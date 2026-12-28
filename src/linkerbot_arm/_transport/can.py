"""Arm callback/FIFO adapter over a managed CAN endpoint.

Motion targets enqueue without waiting; lifecycle/configuration writes observe
physical send results. The native backend owns the shared channel and writer.
No pending motion is replayed and no connection is automatically recovered.
"""

import logging
import queue
import threading
import time
from collections.abc import Callable
from contextlib import contextmanager

import can
from linkerbot_transport import (
    CANRouteKey,
    DeviceFaultError,
    DeviceStateError,
    QueueFullError,
    TransmitHealth,
    TransportError,
    TransportHealth,
    TransportState,
    UnsupportedOperationError,
)
from linkerbot_transport.can import CanInterface, CANTransport
from linkerbot_transport.errors import TimeoutError as TransportTimeoutError
from linkerbot_transport.errors import ValidationError as TransportValidationError

from linkerbot_arm.enable_state import _active_enable, _check_enable, _EnableInterrupted
from linkerbot_arm.exceptions import (
    CANError,
    StateError,
    TimeoutError,
    ValidationError,
    _CheckedSendTimeout,
)

from . import _validate_backend, protocol
from .reception import reception_time
from .targets import TargetQueueMixin, _EnableFrame, _MotionTargetCancelled

logger = logging.getLogger(__name__)


def subscribe_motor(
    dispatcher, callback, motor_id, *, extended=False, extra_id=None, feedback=None
):
    """Use the existing CAN route on managed connections; keep legacy adapters."""
    if isinstance(dispatcher, ManagedCANDispatcher):
        keys = (CANRouteKey(motor_id << 8 if extended else motor_id, extended),)
        if extra_id is not None:
            keys += (CANRouteKey(extra_id, False),)
        dispatcher._subscribe(callback, keys, feedback)
    else:
        dispatcher.subscribe(callback)


def _mapped_error(error: BaseException) -> BaseException:
    if isinstance(error, QueueFullError):
        return queue.Full()
    if isinstance(error, (TransportValidationError, UnsupportedOperationError)):
        return ValidationError(*error.args)
    if isinstance(error, TransportTimeoutError):
        return TimeoutError(*error.args)
    if isinstance(error, DeviceStateError):
        return StateError(*error.args)
    if isinstance(error, (TransportError, DeviceFaultError)):
        return CANError(*error.args)
    return error


def _raise_mapped(error: BaseException):
    mapped = _mapped_error(error)
    if mapped is error:
        raise error
    raise mapped from error


class ManagedCANDispatcher(TargetQueueMixin):
    """Internal endpoint owned by one arm.

    Recovery means closing this arm and constructing a fresh one, which reruns
    motor discovery and initial-state reads. Exposing transport.recover() on a
    live arm would leave its motor caches and enable state stale.
    """

    _native = True
    SEND_QUEUE_SIZE = 2000
    SEND_INTERVAL_S = 0.0003
    MAX_CONSECUTIVE_ERRORS = 10
    JOIN_TIMEOUT_S = 2.0

    def __init__(
        self,
        name: str,
        backend: str,
        model: str,
        side: str,
        on_bus_error: Callable[[Exception], None] | None = None,
        *,
        defer_receive: bool = False,
    ) -> None:
        keys, mask, period = protocol.native.channel(model, side)
        self._axis_drives = tuple(
            drive for _, drive in protocol.native.joints(model, side)
        )
        if "a7lite" in self._axis_drives:
            protocol.require_lite_codec()
        if backend == "socketcan":
            self.SEND_INTERVAL_S = min(self.SEND_INTERVAL_S, period)
        self._init_target_queue()
        self._lock = threading.RLock()
        self._lifecycle_lock = threading.RLock()
        self._subscriptions = ()
        self._feedback_dispatch = None, {}
        self._lite_state = None
        self._standard_state = None
        self._on_bus_error = on_bus_error
        self._error = None
        self._stopped = threading.Event()
        self._available = threading.Event()
        self._recv_thread = None
        self._route = None
        self._transport = None
        self._tx = None
        self._enable_receipts = []
        try:
            self._route_keys = tuple(CANRouteKey(*key) for key in keys)
            # Native routes list the seven joints in arm order before any
            # secondary (e.g. Flash) routes. Never infer axes from ID digits.
            self._axis_indices = {
                key.arbitration_id: i for i, key in enumerate(self._route_keys[:7])
            }
            _validate_backend()
            try:
                from linkerbot_transport.native import NativeDevice
            except ModuleNotFoundError as error:
                if error.name != "linkerbot_transport.native":
                    raise
                raise ValidationError(
                    "Native CAN requires linkerbot-transport with native support"
                ) from error
            self._transport = NativeDevice(
                CANTransport(name, backend),
                identity=f"arm:{model}:{side}",
                arm=True,
                send_period_s=self.SEND_INTERVAL_S,
                fifo_capacity=self.SEND_QUEUE_SIZE,
                join_timeout_s=self.JOIN_TIMEOUT_S,
                # Standard feedback routes double as command IDs. A7 Lite
                # uses only extended frames with masked receive routes.
                standard_tx_ids=tuple(
                    key.arbitration_id
                    for key in self._route_keys
                    if not key.is_extended_id
                ),
            )
            self._tx = self._transport.tx
            self._transport.open()
            from linkerbot_transport import _native

            from .native_cycle import NativeArmCycle

            self._device = _native.ArmDevice(
                self._transport._require_open(), model, side
            )
            self._arm_cycle = NativeArmCycle(self, self._device.cycle)
            if mask is not None:
                self._lite_state = self._device.lite_state
            else:
                self._standard_state = self._device.state
            self._feedback_state = self._lite_state or self._standard_state
            from linkerbot_transport._native_tx import python_time

            self._clock_offset = python_time(0.0)
            self._route = self._transport._attach_route(
                self._device.inbox,
                self._route_keys,
                self._available.set,
            )
            if not defer_receive:
                self._start_receiver()
        except BaseException as error:
            try:
                self.stop()
            except BaseException:
                logger.exception("CANTransport initialization cleanup failed")
            _raise_mapped(error)

    def _start_receiver(self):
        # Startup and the worker must read the primary inbox in sequence.
        self._require_running()
        self._recv_thread = threading.Thread(
            target=self._receive, name="LinkerbotArmCAN.rx", daemon=True
        )
        self._recv_thread.start()
        self._available.set()

    def _read_lite_startup(self):
        try:
            # Discovery has its own 2.5-second budget. Keep the original
            # one-second reply budget for each of the eight registers per axis.
            return self._device.read_lite_startup(
                protocol.lifecycle.startup_timeout_s + 7 * 8, self._clock_offset
            )
        except Exception as error:
            _raise_mapped(error)

    def _read_scalar_startup(self, prepare_p7_wrists=None):
        try:
            # At most 11 required reads and 6 short optional reads per axis.
            budget = protocol.lifecycle.startup_timeout_s + 7 * (11 + 6 * 0.02)
            if prepare_p7_wrists is not None:
                budget += 48  # Existing per-reply and checked-write budgets.
            return self._device.read_scalar_startup(
                budget, self._clock_offset, prepare_p7_wrists
            )
        except protocol.lifecycle.StateError as error:
            raise StateError(str(error)) from error
        except Exception as error:
            _raise_mapped(error)

    def _configure_lite_report_off(self):
        try:
            # Two checked sends per axis (1 s each), plus settling and replies.
            self._device.configure_lite_report_off(15.0)
        except Exception as error:
            _raise_mapped(error)

    def _configure_lite_modes(self, modes, moving, observed):
        try:
            self._device.configure_lite_modes(modes, moving, observed, 17.0)
        except protocol.lifecycle.StateError as error:
            raise StateError(str(error)) from error
        except Exception as error:
            _raise_mapped(error)

    def _read_lite_register(self, axis, index, timeout_s: float) -> bytes:
        revision = self._enable_io_revision()
        try:
            result = self._device.read_lite_register(axis, index, timeout_s, revision)
        except Exception as error:
            _check_enable()
            _raise_mapped(error)
        _check_enable()
        return result

    def _write_lifecycle(self, operation, *args):
        try:
            self._require_running()
            return operation(*args)
        except QueueFullError as error:
            raise queue.Full() from error
        except TransportTimeoutError as error:
            raise _CheckedSendTimeout(
                f"Lifecycle CAN send timed out: {error}"
            ) from error
        except TransportError as error:
            raise CANError(str(error)) from error
        except Exception as error:
            raise CANError(f"Lifecycle CAN send failed: {error}") from error

    def _write_lite_stop(self, motor_id):
        self._write_lifecycle(
            self._device.write_lite_stop, self._axis_indices[motor_id << 8], 1.0
        )

    def _write_lite_enable(self, motor_id, enabled):
        self._write_drive_enable(motor_id, "a7lite", enabled)

    def _axis_for_drive(self, motor_id, drive, *, extended=False):
        axis = self._axis_indices.get(motor_id << 8 if extended else motor_id)
        return axis if axis is not None and self._axis_drives[axis] == drive else None

    def _write_drive_enable(self, motor_id, drive, enabled):
        axis = self._axis_for_drive(motor_id, drive, extended=drive == "a7lite")
        if axis is None:
            return False
        revision = self._enable_io_revision()
        interrupted = None
        try:
            interrupted = self._write_lifecycle(
                self._device.write_drive_enable,
                axis,
                enabled,
                1.0,
                revision,
            )
        finally:
            try:
                _check_enable()
            except _EnableInterrupted as error:
                # If stop raced a completed write, it may already be on the bus.
                error.may_have_sent = interrupted is not False
                raise
        return True

    def _write_drive_parameter(self, operation, axis, *args):
        revision = self._enable_io_revision()
        try:
            self._write_lifecycle(operation, axis, *args, 1.0, revision)
        finally:
            _check_enable()
        return True

    def _write_scalar_mode(self, motor_id, drive, mode):
        axis = self._axis_for_drive(motor_id, drive)
        return axis is not None and self._write_drive_parameter(
            self._device.write_scalar_mode, axis, mode
        )

    def _write_lite_register(self, motor_id, index, data):
        axis = self._axis_for_drive(motor_id, "a7lite", extended=True)
        return axis is not None and self._write_drive_parameter(
            self._device.write_lite_register, axis, index, data
        )

    def _write_lite_reporting(self, motor_id):
        axis = self._axis_for_drive(motor_id, "a7lite", extended=True)
        return axis is not None and self._write_drive_parameter(
            self._device.write_lite_reporting, axis, True
        )

    def _write_h75_hold(self, motor_id, data):
        axis = self._axis_for_drive(motor_id, "h75")
        return axis is not None and self._write_drive_parameter(
            self._device.write_h75_hold, axis, data
        )

    def _enable_io_revision(self):
        with self._lock:
            _check_enable()
            self._require_running()
            return (
                self._device.enable_io_revision()
                if _active_enable.get() is not None
                else None
            )

    def _begin_lite_status(self, motor_id):
        return self._begin_checked_status(
            self._device.begin_lite_status, self._axis_indices[motor_id << 8]
        )

    def _begin_p7_status(self, motor_id, rest):
        return self._begin_checked_status(
            self._device.begin_p7_status, self._axis_indices[motor_id], rest
        )

    def _begin_checked_status(self, operation, axis, *args):
        revision = self._enable_io_revision()
        try:
            probe = self._write_lifecycle(operation, axis, *args, 1.0, revision)
        except Exception:
            _check_enable()
            raise
        _check_enable()
        return probe

    def _write_h75_brake(self, motor_id, release):
        axis = self._axis_indices.get(motor_id)
        if axis is None or self._axis_drives[axis] != "h75":
            return False
        revision = self._enable_io_revision()
        try:
            self._write_lifecycle(
                self._device.write_h75_brake,
                axis,
                release,
                1.0,
                revision,
            )
        except Exception:
            _check_enable()
            raise
        _check_enable()
        return True

    def _write_maintenance(self, motor_id, drive, operation):
        axis = self._axis_indices.get(motor_id, self._axis_indices.get(motor_id << 8))
        if (
            axis is None
            or self._axis_drives[axis] != protocol.native.layout(drive)["wrist"]
        ):
            return False
        revision = self._enable_io_revision()
        try:
            self._write_lifecycle(
                self._device.write_maintenance, axis, operation, 1.0, revision
            )
        except Exception:
            _check_enable()
            raise
        _check_enable()
        return True

    def _finish_lite_status(self, probe, timeout_s):
        return self._finish_checked_status(
            self._device.finish_lite_status, probe, timeout_s
        )

    def _finish_p7_status(self, probe, timeout_s):
        return self._finish_checked_status(
            self._device.finish_p7_status, probe, timeout_s
        )

    def _finish_checked_status(self, operation, probe, timeout_s):
        try:
            received = operation(probe, timeout_s)
        except Exception as error:
            _check_enable()
            _raise_mapped(error)
        _check_enable()
        return received + self._clock_offset

    def _read_p7_flash(self, motor_id, index, timeout_s: float) -> bytes:
        revision = self._enable_io_revision()
        try:
            data = self._device.read_p7_flash(
                self._axis_indices[motor_id], index, timeout_s, revision
            )
        except Exception as error:
            _check_enable()
            _raise_mapped(error)
        _check_enable()
        return data

    def _write_p7_flash(self, motor_id, index, data) -> None:
        self._write_drive_parameter(
            self._device.write_p7_flash, self._axis_indices[motor_id], index, data
        )

    def _read_scalar_diagnostic(
        self, motor_id, opcode, relay, timeout_s: float
    ) -> bytes:
        # A7's check_alive shares this request slot with the version command.
        with relay._request_ownership(timeout_s) as deadline:
            self._require_running()
            try:
                return self._device.read_scalar_diagnostic(
                    self._axis_indices[motor_id],
                    opcode,
                    max(1e-9, deadline - time.monotonic()),
                )
            except Exception as error:
                _raise_mapped(error)

    def _read_scalar_state(self, motor_id, opcode, relay, timeout_s):
        relay._validate_timeout(timeout_s)
        if (
            motor_id not in self._axis_indices
            or not 0 < timeout_s < threading.TIMEOUT_MAX
        ):
            return None  # Preserve standalone injected and zero-timeout requests.
        with relay._request_ownership(timeout_s) as deadline:
            revision = self._enable_io_revision()
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError("No data received within 0ms")
            try:
                data, received = self._device.read_scalar_state(
                    self._axis_indices[motor_id],
                    opcode,
                    remaining,
                    revision,
                )
            except Exception as error:
                _check_enable()
                _raise_mapped(error)
            _check_enable()
            return data, received + self._clock_offset, deadline

    def _begin_scalar_state(self, motor_id, opcode):
        revision = self._enable_io_revision()
        try:
            result = self._device.begin_scalar_state(
                self._axis_indices[motor_id], opcode, 1.0, revision
            )
        except Exception as error:
            _check_enable()
            _raise_mapped(error)
        _check_enable()
        return result

    def _finish_scalar_state(self, probe, timeout_s):
        try:
            data, received = self._device.finish_scalar_state(probe, timeout_s)
        except Exception as error:
            _check_enable()
            _raise_mapped(error)
        _check_enable()
        return data, received + self._clock_offset

    @property
    def can_interface(self) -> CanInterface:
        return self._transport.can_interface

    def subscribe(self, callback: Callable[[can.Message], None]) -> None:
        self._subscribe(callback, None)

    def _subscribe(self, callback, keys, feedback=None) -> None:
        with self._lock:
            self._require_running()
            if not any(item[0] == callback for item in self._subscriptions):
                self._subscriptions += ((callback, keys, feedback),)
                self._update_callbacks()

    def unsubscribe(self, callback: Callable[[can.Message], None]) -> None:
        with self._lock:
            self._subscriptions = tuple(
                item for item in self._subscriptions if item[0] != callback
            )
            self._update_callbacks()

    @property
    def _feedback_handlers(self):
        return self._feedback_dispatch[0]

    def _update_callbacks(self) -> None:
        # Keep the fast handlers and ordered fan-out from the same revision.
        callbacks = {
            route: tuple(
                callback
                for callback, keys, _ in self._subscriptions
                if keys is None or route in keys
            )
            for route in self._route_keys
        }
        # A raw subscriber or a missing motor requires normal ordered fan-out.
        fast = None
        if self._feedback_state is not None and len(self._subscriptions) == 7:
            shift = 8 if self._lite_state is not None else 0
            handlers = {
                keys[0].arbitration_id >> shift: handle
                for _, keys, handle in self._subscriptions
                if handle is not None and keys
            }
            if len(handlers) == 7 and all(len(v) == 1 for v in callbacks.values()):
                fast = handlers
        self._feedback_dispatch = fast, callbacks

    def send(self, message: can.Message) -> None:
        with self._lock:
            self._require_running()
            try:
                # One FIFO endpoint preserves ordering across all seven joints,
                # including reads, mode writes, calibration and stop commands.
                self._tx.submit_fifo(message, endpoint_id="arm")
            except Exception as error:
                _raise_mapped(error)
        return None

    @contextmanager
    def _target_admission(self):
        with self._lock:
            self._require_running()
            try:
                yield
            except (
                DeviceFaultError,
                DeviceStateError,
                TransportValidationError,
            ) as error:
                # A native session can fail before the RX thread reports it.
                # Leave queue and deadline errors for the individual callers.
                _raise_mapped(error)

    def _submit_latest_position(self, work, deadline, **options):
        with self._target_admission():
            return super()._submit_latest_position(work, deadline, **options)

    def _submit_target_frames(self, frames, **options):
        with self._target_admission():
            frames = tuple(frames)
            if frames and isinstance(frames[0], _EnableFrame):
                # The native writer only accepts CAN frames. Pair this
                # admission check with stop's locked receipt cancellation.
                _check_enable()
                receipt = self._tx.submit_fifo_batch(
                    tuple(item.frame for item in frames),
                    endpoint_id="arm",
                    **options,
                )
                self._enable_receipts = [
                    r for r in self._enable_receipts if not r.done()
                ]
                self._enable_receipts.append(receipt)
                return receipt
            return self._tx.submit_fifo_batch(frames, endpoint_id="arm", **options)

    def _cancel_native_enable(self):
        with self._lock:
            self._device.interrupt_enable_io()
            pending = tuple(r for r in self._enable_receipts if not r.done())
            if pending:
                self._tx.cancel_endpoint(
                    "arm",
                    _MotionTargetCancelled("Enable interrupted"),
                    receipts=pending,
                    wait=False,
                )

    def _require_running(self) -> None:
        if self._error is not None:
            raise CANError(str(self._error)) from self._error
        if self._stopped.is_set():
            raise RuntimeError("CAN dispatcher is stopped")

    def _fail_checked_sends(self, error):
        # The endpoint close may block on the same backend write. Wake native
        # callers before stopping workers, just as for the Python receipt path.
        device = getattr(self, "_device", None)
        if device is not None:
            device.cancel_lifecycle_writes()
        super()._fail_checked_sends(error)

    def _fault(self, error: Exception) -> None:
        with self._lock:
            if self._stopped.is_set() or self._error is not None:
                return
            self._error = _mapped_error(error)
            if isinstance(error, DeviceStateError):
                # A disconnected bus closes every inbox with ClosedError. Keep
                # the physical cause for the arm's fault callback and callers.
                try:
                    health = self._transport.get_health()
                except Exception:
                    logger.warning("CAN fault diagnostics unavailable", exc_info=True)
                else:
                    if health.state is TransportState.FAULTED and health.last_error:
                        self._error = CANError(health.last_error)
            # Discard unclaimed work before the fault callback can block recovery.
            try:
                self._tx.cancel_endpoint("arm", self._error, wait=False)
            except Exception:
                # Checked callers still need to wake before fault cleanup.
                logger.exception("Failed to cancel pending arm CAN sends")
        self._fail_checked_sends(self._error)
        self._available.set()

    def _receive(self) -> None:
        try:
            while not self._stopped.is_set():
                self._available.wait()
                self._available.clear()
                if self._stopped.is_set() or self._error is not None:
                    break
                while not self._stopped.is_set() and self._error is None:
                    handlers, by_route = self._feedback_dispatch
                    if handlers is not None:
                        packet = self._feedback_state.try_receive(
                            self._route._inbox, self._clock_offset
                        )
                        if packet is None:
                            break
                        if not packet:
                            continue
                        identifier, timestamp, payload = packet
                        if identifier is not None:
                            if self._stopped.is_set() or self._error is not None:
                                break
                            try:
                                motor = (
                                    (identifier >> 8) & 255
                                    if self._lite_state is not None
                                    else identifier
                                )
                                handlers[motor](identifier, timestamp, payload)
                            except Exception:
                                logger.exception("Error in arm CAN receive callback")
                            continue
                        received = self._route._decode(payload)
                    else:
                        received = self._route.try_receive()
                    if received is None:
                        break
                    # Route classification already happened in transport.
                    # Do not wake the six unrelated motor decoders.
                    callbacks = by_route.get(received.route_key, ())
                    if not callbacks:
                        continue
                    with reception_time(received.received_at_s):
                        for callback in callbacks:
                            if self._stopped.is_set() or self._error is not None:
                                break
                            try:
                                callback(received.message)
                            except Exception:
                                logger.exception("Error in arm CAN receive callback")
                if self._route.get_health().overflows:
                    raise CANError("arm receive queue overflowed; feedback was lost")
        except Exception as error:
            self._fault(error)
        finally:
            if self._error is not None:
                if self._on_bus_error is not None:
                    try:
                        self._on_bus_error(self._error)
                    except Exception:
                        logger.exception("Error in arm bus-fault callback")
                try:
                    self.stop()
                except Exception:
                    logger.exception("CANTransport fault cleanup failed; retry close")

    def stop(self) -> None:
        self._fail_checked_sends(CANError("CAN connection is closing"))
        periodic = getattr(self, "_arm_periodic_scheduler", None)
        if periodic is not None:
            periodic.close()
        errors = []
        with self._lifecycle_lock:
            with self._lock:
                self._stopped.set()
                self._subscriptions = ()
                self._feedback_dispatch = None, {}
            self._available.set()
            # NativeDevice owns its TX endpoint. Closing it must leave other
            # devices' queues and shared channel alive.
            if self._transport is not None:
                try:
                    self._transport.close()
                except Exception as error:
                    errors.append(error)
            thread = self._recv_thread
        # Never hold the operation lock while joining a callback that can close.
        if thread is not None and thread.ident is not None:
            if thread is not threading.current_thread():
                thread.join(self.JOIN_TIMEOUT_S)
                if thread.is_alive():
                    errors.append(TimeoutError("arm CAN receive worker did not stop"))
        if errors:
            _raise_mapped(errors[-1])

    def get_health(self) -> tuple[TransportHealth, TransmitHealth]:
        """Connection health and the actual asynchronous transmit queue."""
        return self._transport.get_health(), self._tx.get_health()

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_value, traceback):
        self.stop()
