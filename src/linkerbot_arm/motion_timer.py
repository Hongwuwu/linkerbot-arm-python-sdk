"""Timer-based motion state tracker with reset support."""

import math
import threading
from collections.abc import Callable
from contextlib import contextmanager

from linkerbot_transport import _native

from linkerbot_arm.exceptions import StateError


class MotionTimer:
    """Track motion state using an estimated duration timer.

    Supports resetting the timer when a new motion starts before the
    previous one finishes.

    Usage::

        timer = MotionTimer()
        timer.start(2.0)        # expect motion to take 2s
        timer.is_moving()       # True
        timer.start(3.0)        # new move resets the timer to 3s
        timer.wait_done()       # block until motion finishes
        timer.is_moving()       # False
    """

    def __init__(self) -> None:
        self._lock = threading.RLock()
        self._enable_lock = threading.Lock()
        self._enable_cancel = None
        self._stops_in_progress = 0
        self._disables_in_progress = 0
        self._event = _native.ArmMotionClock()
        self._external_cancel: threading.Event | None = None
        self._worker_ident = None
        self._worker_error = None
        self._closing = False
        self._halted = False

    def _begin_worker(self):
        self._worker_ident = threading.get_ident()
        self._worker_error = None

    @property
    def _stream_active(self):
        return self._event.reserved()

    @_stream_active.setter
    def _stream_active(self, active):
        if active:
            if not self._event.reserve():
                raise StateError("Cannot start new motion while arm is moving")
        else:
            self._event.release()

    def _is_worker_thread(self):
        return self._worker_ident == threading.get_ident()

    def _wait_worker_done(self, *, report_error=False):
        if self._is_worker_thread():
            raise StateError("Cannot wait for motion cleanup from its own worker")
        # Older Windows locks do not interrupt an unbounded wait for Python
        # signal handlers. Return to Python periodically without releasing the
        # worker's resources or treating a timeout as completion.
        while not self._event.wait_released(0.05):
            pass
        failure = self._worker_error
        if report_error and failure is not None:
            error, original = failure
            raise error.with_traceback(original)

    def start(self, duration: float) -> None:
        """Start or reset the motion timer.

        If already moving, cancels the previous timer and starts a new one.
        """
        _validate_timeout(duration, name="duration")
        with self._lock:
            self._require_admission()
            if self._stream_active:
                raise StateError(
                    "A host trajectory is still planning, streaming or cleaning up"
                )
            if self._external_cancel is not None and self._external_cancel.is_set():
                self.cancel()
                return
            self._event.start(duration)

    def is_moving(self) -> bool:
        """Return whether motion is in progress."""
        return self._stream_active or not self._event.is_set()

    def wait_done(self, timeout: float | None = None) -> bool:
        """Block until motion completes.

        Returns True if motion finished, False if timed out.
        """
        if timeout is not None:
            _validate_timeout(timeout, name="timeout")
        external = self._external_cancel
        if external is None and timeout is not None and timeout <= 0.1:
            return self._event.wait(timeout)
        # Cancellable home must also wake if the stop request arrives before
        # the stop worker gets to the SDK. Return to the interpreter for Python
        # signal handling during long waits, including on Windows.
        import time

        deadline = None if timeout is None else time.monotonic() + timeout
        quantum = 0.01 if external is not None else 0.1
        while not self._event.is_set():
            if external is not None and external.is_set():
                self.cancel()
                return True
            remaining = None if deadline is None else deadline - time.monotonic()
            if remaining is not None and remaining <= 0:
                return False
            if self._event.wait(
                quantum if remaining is None else min(quantum, remaining)
            ):
                return True
        return True

    def cancel(self) -> None:
        """Cancel the timer and mark motion as done immediately."""
        with self._lock:
            try:
                self._event.request_cancel()
            finally:
                self._event.set()

    def _planner_cancel(self):
        """Use a Python callback only for an external cancellation signal."""
        if self._external_cancel is not None:
            return lambda: self._wait_cancelled(0)
        return self._event

    def _wait_receipt(self, receipt, guard=None):
        """Wake on terminal delivery or cancellation, not on each CAN frame."""
        if not receipt.done():
            # Bind only the native clock, never this timer or the live arm.
            # A late notification from a cancelled path cannot complete a
            # newer one: only that path's own receipt determines completion.
            receipt.add_done_callback(self._event.notify_delivery)
            while not receipt.done():
                # Periodically return for user-owned Events and Python signals.
                timeout = 0.002 if self._external_cancel is not None else 0.1
                if self._event.wait_cancelled(timeout, True) or self._wait_cancelled(0):
                    return False
                if guard is not None:
                    guard()
        return not self._wait_cancelled(0)

    def _wait_cancelled(self, timeout: float) -> bool:
        """Interrupt a host-streaming delay without confusing timer expiry."""
        cancelled = (
            self._event.wait_cancelled(timeout)
            if timeout > 0
            else self._event.cancelled()
        )
        return cancelled or (
            self._external_cancel is not None and self._external_cancel.is_set()
        )

    def _run_unless_cancelled(self, action: Callable[[], None]) -> bool:
        """Serialize target admission with cancellation, never physical I/O."""
        with self._lock:
            if self._wait_cancelled(0):
                return False
            action()
            return True

    def _start_with_target(
        self, duration: Callable[[], float], action: Callable[[], None]
    ) -> None:
        with self._lock:
            self._require_admission()
            if self.is_moving():
                raise StateError("Cannot start new motion while arm is moving")
            if self._external_cancel is not None and self._external_cancel.is_set():
                self.cancel()
                return
            try:
                # The caller validates the target first. Reject unusable motion
                # parameters before admission, then time from accepted submission.
                seconds = duration()
                _validate_timeout(seconds, name="duration")
                if self._external_cancel is not None and self._external_cancel.is_set():
                    self.cancel()
                    return
                action()
                self.start(seconds)
            except BaseException:
                self.cancel()
                raise

    def _plan_and_start(
        self, plan: Callable, duration: Callable, action: Callable, *, guard=None
    ) -> None:
        """Own point planning through target admission, without locking out stop.

        Cancellation during IK must not be cleared by starting a later timer.
        Handoff to the timer is atomic with target admission; failed/cancelled
        planning releases busy state only after the planner has unwound.
        """
        with self._stream_scope(guard=guard) as active:
            if not active or self._wait_cancelled(0):
                return
            target = plan()
            with self._lock:
                if self._wait_cancelled(0):
                    return
                seconds = duration(target)
                _validate_timeout(seconds, name="duration")
                if self._wait_cancelled(0):
                    return
                action(target)
                if self._wait_cancelled(0):
                    return
                # Keep the reservation until the worker bookkeeping is also
                # complete, including a zero-duration target.
                self._require_admission()
                self._event.handoff(seconds)

    @contextmanager
    def _stream_scope(self, *, guard=None):
        """Reserve motion ownership without starting an estimated countdown.

        Planning/cleanup stay busy even after cancellation, so another motion
        cannot replace their temporary parameters before the owner unwinds.
        The stop caller never waits for planning to finish to set cancellation.
        """
        with self._lock:
            self._require_admission()
            if guard is not None:
                guard()
            self._stream_active = True
            self._begin_worker()
        try:
            with self._lock:
                active = not self._wait_cancelled(0)
                if not active:
                    self._event.request_cancel()
            yield active
        except BaseException as error:
            self._worker_error = error, error.__traceback__
            raise
        finally:
            with self._lock:
                self._worker_ident = None
                self._stream_active = False

    def _run_stream(self, action: Callable, *, blocking: bool, guard=None):
        """Reserve a stream before returning; async failures remain on the owner."""
        if blocking:
            with self._stream_scope(guard=guard) as active:
                if active:
                    action()
            return
        ready = threading.Event()
        admitted = False
        errors = []

        def work():
            nonlocal admitted
            try:
                with self._stream_scope(guard=guard) as active:
                    admitted = True
                    ready.set()
                    if active:
                        action()
            except BaseException as error:
                errors.append(error)
            finally:
                ready.set()

        threading.Thread(target=work, name="arm-csp-point", daemon=True).start()
        ready.wait()
        if not admitted:
            raise errors[0]

    @contextmanager
    def _cancellation_scope(self, cancel_event: threading.Event):
        with self._lock:
            if self._external_cancel is not None:
                raise RuntimeError("A cancellable home is already running")
            self._external_cancel = cancel_event
        try:
            yield
        finally:
            with self._lock:
                self._external_cancel = None

    def _require_admission(self):
        if getattr(self, "_halted", False):
            raise StateError("Motion stopped; call resume() before new motion")
        if self._closing and not self._is_worker_thread():
            raise StateError(
                "Arm connection is closing or closed; new motion is unavailable"
            )


class CancellableHomeMixin:
    def home_cancellable(self, cancel_event: threading.Event) -> None:
        """Run home with cooperative cancellation for lifecycle integrations.

        Cancellation ends waiting and prevents new host-streamed targets. The
        caller must also call emergency_stop() or disable() to stop the motors;
        already accepted CAN frames keep their existing FIFO order.
        """
        with self._motion_timer._cancellation_scope(cancel_event):
            self.home(blocking=True)


def _validate_timeout(value: float, *, name: str) -> None:
    if not isinstance(value, (int, float)) or isinstance(value, bool):
        raise ValueError(f"{name} must be a finite, non-negative number")
    if not math.isfinite(value) or value < 0:
        raise ValueError(f"{name} must be a finite, non-negative number")
