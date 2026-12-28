"""Measured drive enable feedback, separate from command/lifecycle caches."""

import logging
import math
import queue
import threading
import time
from contextlib import contextmanager
from contextvars import ContextVar
from dataclasses import dataclass, replace
from typing import Literal

from linkerbot_transport import _native
from linkerbot_transport._native_tx import monotonic

from .exceptions import (
    CANError,
    StateError,
    TimeoutError,
    ValidationError,
    _CheckedSendTimeout,
)

logger = logging.getLogger(__name__)
_MAX_AGE_S = 0.5
_ENABLE_WAIT_SLICE_S = 0.01
_active_enable = ContextVar("active_arm_enable", default=None)


class _EnableInterrupted(Exception):
    """Internal unwind for a software stop during enable."""

    may_have_sent = False


def _check_enable():
    event = _active_enable.get()
    if event is not None and event.is_set():
        raise _EnableInterrupted("Enable interrupted by software stop")


def _enable_sleep(seconds):
    event = _active_enable.get()
    if event is None:
        time.sleep(seconds)
    elif event.wait(seconds):
        _check_enable()


@contextmanager
def _enable_wait_lock(lock):
    if _active_enable.get() is None:
        with lock:
            yield
        return
    _check_enable()
    while not lock.acquire(timeout=_ENABLE_WAIT_SLICE_S):
        _check_enable()
    try:
        _check_enable()
        yield
    finally:
        lock.release()


@dataclass(frozen=True, slots=True)
class JointEnableState:
    """One drive reply. None means unknown, never an assumed enabled state.

    ``received_at`` uses the host monotonic clock. ``fault_code=None`` means
    the enable reply does not carry a fault code, not that the drive is healthy.
    """

    motor_id: int
    enabled: bool | None = None
    received_at: float | None = None
    fault_code: int | None = None
    error: str | None = None
    motion_blocked_by: str | None = None

    @property
    def motion_ready(self) -> bool:
        """Whether this sample and the SDK's position admission checks agree."""
        return (
            self.enabled is True
            and self.is_fresh()
            and not self.fault_code
            and self.motion_blocked_by is None
        )

    def is_fresh(self, max_age_s: float = _MAX_AGE_S) -> bool:
        _validate_timeout(max_age_s)
        return (
            self.enabled is not None
            and self.received_at is not None
            and 0 <= monotonic() - self.received_at <= max_age_s
        )


@dataclass(frozen=True, slots=True)
class ArmEnableState:
    """Per-axis measured enable feedback, ordered J1 through J7."""

    joints: tuple[JointEnableState, ...]
    connected: bool

    @property
    def state(self) -> Literal["enabled", "disabled", "partial", "unknown"]:
        """Aggregate valid feedback; expired replies produce unknown."""
        if not self.is_fresh():
            return "unknown"
        if all(joint.enabled for joint in self.joints):
            return "enabled"
        if any(joint.enabled for joint in self.joints):
            return "partial"
        return "disabled"

    def is_fresh(self, max_age_s: float = _MAX_AGE_S) -> bool:
        _validate_timeout(max_age_s)
        return (
            self.connected
            and bool(self.joints)
            and all(joint.is_fresh(max_age_s) for joint in self.joints)
        )


def _validate_timeout(timeout):
    if (
        isinstance(timeout, bool)
        or not isinstance(timeout, (int, float))
        or not math.isfinite(timeout)
        or timeout <= 0
    ):
        raise ValidationError("timeout must be a finite positive number")


class _MotorEnableFeedback:
    def _read_control_mode(self):
        raw = self._read_position_mode()
        for mode, code in self._position_modes.items():
            if raw == code:
                return mode
        raise StateError(
            f"Motor {self._id} reports mode {raw}; disable before changing control mode"
        )

    def _init_enable_feedback(self):
        self._enable_feedback: JointEnableState | None = None
        self._enable_pending = False
        self._enable_seen_active = False
        self._enable_receiving_lock = threading.Lock()
        self._enable_changing = False
        self._enable_since = -math.inf
        self._status_signal = None
        self._status_waiters = 0

    def _wait_status(self, timeout_s, sample):
        """Wait on the existing status publisher without a polling thread."""
        with self._enable_receiving_lock:
            if self._status_signal is None:
                self._status_signal = _native.arm_lifecycle.status_signal()
            self._status_waiters += 1
        result = None

        def ready():
            nonlocal result
            _check_enable()
            result = sample()
            return result is not None

        try:
            _native.arm_lifecycle.wait_status(
                self._status_signal, timeout_s, _active_enable.get() is not None, ready
            )
            return result
        finally:
            with self._enable_receiving_lock:
                self._status_waiters -= 1

    @contextmanager
    def _enable_command(self, enabled):
        _check_enable()
        with self._enable_receiving_lock:
            self._enable_changing = True
            self._enable_feedback = None
            was_pending = self._enable_pending
            if enabled:
                self._enable_pending = True
        try:
            yield
        except _EnableInterrupted as error:
            if not error.may_have_sent:
                self._enable_pending = was_pending
            raise
        else:
            if not enabled:
                self._enable_pending = False
        finally:
            with self._enable_receiving_lock:
                # Drop both old replies and replies delivered while the
                # write was queued. Arm enable reads back after the send.
                self._enable_since = monotonic()
                self._enable_feedback = None
                self._enable_changing = False

    def _publish_enable_feedback(self, sample):
        with self._enable_receiving_lock:
            if not self._enable_changing and sample.received_at >= self._enable_since:
                # Reject older buffered replies as well as pre-command ones.
                self._enable_since = sample.received_at
                self._enable_feedback = sample
                if sample.enabled is not None:
                    self._enable_seen_active = sample.enabled
            if self._status_waiters:
                self._status_signal.notify()

    def _observe_scalar_state(self, opcode, timeout_s):
        observe = getattr(self._dispatcher, "_read_scalar_state", None)
        if observe is not None:
            return observe(self._id, opcode, self._get_relay(opcode), timeout_s)
        return None

    def _query_scalar_enable_state(self, opcode, timeout_s):
        with _enable_wait_lock(self._enable_query_lock):
            after = monotonic()
            observed = self._observe_scalar_state(opcode, timeout_s)
            if observed is None:
                value = self._read_register(opcode, timeout_s)[0]
            else:
                data, after, deadline = observed
                value = data[0]
            if value not in (0, 1):
                raise StateError(
                    f"Motor {self._id} returned invalid enable state {value}"
                )

            def current():
                sample = self._enable_feedback
                return (
                    sample
                    if sample is not None and sample.received_at >= after
                    else None
                )

            sample = current()
            if sample is None and observed is not None:
                # The native observer fences the reply at TX claim. Publish it
                # once through the primary reader, including H75 brake invalidation.
                sample = self._wait_status(max(0, deadline - time.monotonic()), current)
            if sample is None:
                raise StateError(f"Motor {self._id} has no fresh enable feedback")
            return sample


def _warn_enable(motor, error):
    side = (
        "left"
        if 61 <= motor._id <= 67
        else "right"
        if 51 <= motor._id <= 57
        else "unknown"
    )
    joint = motor._id % 10
    logger.warning(
        "%s J%d motor %d has no confirmed enable feedback; please check "
        "(电机没有使能确认反馈，请检查): %s",
        side,
        joint,
        motor._id,
        error,
    )


def _confirm_enable(motor):
    """Only feedback failures are nonfatal; actuator sends happen outside this."""
    query = getattr(motor, "_query_enable_after_command", motor._query_enable_state)

    def read(timeout_s):
        try:
            _check_enable()
            sample = query(timeout_s)
            _check_enable()
        except _CheckedSendTimeout:
            raise
        except (TimeoutError, StateError) as error:
            sample = motor._enable_feedback
            return (
                None,
                (sample.fault_code or 0) if sample is not None else 0,
                str(error),
            )
        return sample.enabled, sample.fault_code or 0, sample.error or ""

    native = _native.arm_lifecycle
    try:
        actual, reason = native.confirm_enable(motor._id, read)
    except native.StateError as error:
        raise StateError(str(error)) from error
    motor._enabled = actual
    if actual is not None:
        motor._enable_pending = False
    if actual is not True:
        _warn_enable(motor, reason)
    return actual is True


class _ArmEnableStateMixin:
    def get_enable_state(
        self, refresh: bool = True, timeout: float = 1.0
    ) -> ArmEnableState:
        """Query actual drive status, or read cached replies without CAN I/O.

        ``timeout`` is the reply budget per joint. Failed queries return an
        unknown joint with an error. No enable/disable/mode/target writes occur.
        Closed or faulted connections return unknown without issuing requests.
        """
        if not isinstance(refresh, bool):
            raise ValidationError("refresh must be a bool")
        _validate_timeout(timeout)
        joints = []
        for i, motor in enumerate(self._motors):
            connected = not (
                getattr(self, "_closed", False)
                or getattr(self, "_closing", False)
                or getattr(self, "_bus_error", None) is not None
            )
            if not connected:
                joints.append(
                    JointEnableState(
                        motor._id,
                        error="Arm connection is unavailable",
                        motion_blocked_by="disconnected",
                    )
                )
                continue
            if refresh:
                try:
                    sample = motor._query_enable_state(timeout)
                except queue.Full:
                    sample = JointEnableState(motor._id, error="CAN send queue is full")
                except (TimeoutError, StateError, CANError) as error:
                    sample = JointEnableState(motor._id, error=str(error))
            else:
                sample = getattr(motor, "_enable_feedback", None)
                if sample is None:
                    sample = JointEnableState(motor._id, error="No enable feedback")
            reason = (
                "faulted"
                if sample.fault_code
                else "enable_unconfirmed"
                if not sample.is_fresh()
                else "disabled"
                if not sample.enabled
                else self._joint_motion_block(i)
            )
            if reason is None and self._motion_timer._halted:
                reason = "software_stopped"
            joints.append(replace(sample, motion_blocked_by=reason))
        connected = not (
            getattr(self, "_closed", False)
            or getattr(self, "_closing", False)
            or getattr(self, "_bus_error", None) is not None
        )
        if not connected:
            # The link may disappear midway through a multi-axis read. Never
            # return usable status from its previous generation.
            joints = [
                JointEnableState(
                    j.motor_id,
                    error="Arm connection is unavailable",
                    motion_blocked_by="disconnected",
                )
                for j in joints
            ]
        return ArmEnableState(tuple(joints), connected)

    def is_software_stopped(self) -> bool:
        """Read this SDK session's motion-stop latch, without bus I/O.

        This does not report a physical emergency-stop switch or prove that a
        drive has stopped moving. enable() does not clear this latch.
        """
        return self._motion_timer._halted
