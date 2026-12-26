"""Arm protocol adapter for native DeviceSession cycles.

No Python callback participates in the send timeline. The existing transport
notification worker publishes receipts, accepted-target caches and diagnostics.
"""

import logging
import threading
import time
from contextlib import contextmanager
from functools import partial

from linkerbot_transport import SendOutcome
from linkerbot_transport._native_tx import (
    _frame,
    microseconds,
    monotonic,
    native_time,
    python_time,
)
from linkerbot_transport.errors import (
    DeviceFaultError,
    DeviceStateError,
    TransportError,
)
from linkerbot_transport.errors import TimeoutError as TransportTimeoutError
from linkerbot_transport.errors import ValidationError as TransportValidationError

from linkerbot_arm.arm.common.model import AngleState
from linkerbot_arm.exceptions import CANError, StateError, TimeoutError, ValidationError

from .feedback_slots import _PositionReceipt
from .targets import PreparedTarget

logger = logging.getLogger(__name__)


def _encode(targets):
    return [(target.motor._id, _frame(target.message)) for target in targets]


class NativeArmCycle:
    native_time = staticmethod(native_time)

    def __init__(self, dispatcher, driver):
        self.dispatcher = dispatcher
        self._lock = threading.RLock()
        self._plans = {}
        self._monitors = {}
        self._next_check = 0.0
        self.driver = driver
        dispatcher._transport._cycle_notify = self._notify

    def poll_lite(self, arm, queries, interval, slots):
        frames = [(m._id, _frame(q)) for m, q in zip(arm._motors, queries, strict=True)]
        with self._lock:
            self.driver.poll_lite(
                id(arm),
                frames,
                interval,
                native_time(monotonic()),
                slots is not None,
            )
            self._monitor(
                arm,
                [
                    (motor, lambda m: m._type2_sample[1], "Type2", 0.5)
                    for motor in arm._motors
                ],
            )

    def poll_drive(self, motor, combined, intervals, slots, *, monitors=()):
        with self._lock:
            self.driver.poll_drive(
                id(motor),
                self.dispatcher._standard_state,
                motor._id,
                combined,
                list(intervals.items()),
                slots.interval_s if slots else None,
                native_time(slots.epoch if slots else monotonic()),
            )
            self._monitor(motor, monitors)

    def _monitor(self, owner, monitors):
        self._monitors.pop(id(owner), None)
        if monitors:
            self._monitors[id(owner)] = [
                [motor, get_received, description, timeout, False]
                for motor, get_received, description, timeout in monitors
            ]

    def remove(self, owner):
        with self._lock:
            self.driver.replace(id(owner), [])
            self._monitors.pop(id(owner), None)

    def _notify(self):
        with self._lock:
            self._drain()
            if not self._monitors:
                return
            now = monotonic()
            if now < self._next_check:
                return
            self._next_check = now + 0.1
            for group in self._monitors.values():
                for row in group:
                    motor, get_received, description, timeout, warned = row
                    received = get_received(motor)
                    stale = received is not None and now - received > timeout
                    if stale and not warned:
                        logger.error(
                            "Motor %d lost %s feedback", motor._id, description
                        )
                    row[4] = stale

    @staticmethod
    def _targets(points, index, mid):
        if isinstance(points, tuple):
            path, motors, cache = points
            # Slotted axes can arrive in any order, but all events for one
            # waypoint precede the next. Sample the native row just once.
            if index not in cache:
                cache.clear()
                cache[index] = {
                    m._id: PreparedTarget(
                        m,
                        None,
                        {
                            "_control_angle": AngleState(angle=a, timestamp=0),
                        },
                    )
                    for m, a in zip(motors, path[index], strict=True)
                }
            row = cache[index]
            return (row[mid],) if mid is not None else row.values()
        if index:
            points.pop(index - 1, None)
        row = points[index]
        if mid is None:
            return row
        return (next(t for t in row if t.motor._id == mid),)

    def _publish_targets(self, targets, child):
        # Never let a late completion overwrite a newer direct/stop command.
        with self._lock:
            if child.outcome is SendOutcome.DISPATCHED:
                for target in targets:
                    if target.motor._target_receipt is child:
                        target.commit()

    def _drain(self, cancellation=None):
        # Runs independently of the admission lock. The thread publishing a
        # checked send must never wait behind a caller waiting on its receipt.
        for key, index, mid, ticket, state in self.driver.drain():
            receipt, points = self._plans[key]
            if ticket is not None:
                targets = self._targets(points, index, mid if state == "axis" else None)
                child = self.dispatcher._tx.observe(ticket, len(targets))
                status, _, accepted, *_ = ticket.result()
                stamp = time.time() - (monotonic() - python_time(accepted))
                for target in targets:
                    angle = target.updates.get("_control_angle")
                    if angle is not None:
                        angle.timestamp = stamp
                    target.motor._target_receipt = child
                    if status == "dispatched":
                        target.commit()
                if status == "pending":
                    child.add_done_callback(partial(self._publish_targets, targets))
                if receipt.begin_send(admitted=True):
                    receipt.add(child)
                continue
            del self._plans[key]
            if state == "superseded":
                receipt.supersede()
            elif state == "cancel":
                receipt.seal(
                    cancellation or StateError("Scheduled position target cancelled")
                )
            elif state == "done":
                receipt.seal()
            else:
                receipt.seal(
                    CANError(state) if "dispatch" in state else TimeoutError(state)
                )

    def _submit(self, points, submit, *, frame_count=None, path=None, revoke=None):
        dispatcher = self.dispatcher
        with dispatcher._target_lock, self._lock:
            if dispatcher._motion_paused:
                raise StateError("Motion stopped; call resume() before new targets")
            dispatcher._require_running()
            receipt = _PositionReceipt(
                frame_count or sum(map(len, points)), clock=monotonic
            )
            key = id(receipt)
            # Keep the receipt alive before native admission. An adapter can
            # raise after C++ accepts the path but before it returns the result.
            self._plans[key] = (
                receipt,
                path if path is not None else dict(enumerate(points)),
            )
            try:
                try:
                    accepted = submit(key)
                except BaseException:
                    if revoke is None:
                        del self._plans[key]
                    else:
                        try:
                            revoke(key)
                            self._drain()
                        except BaseException:
                            # Leave the plan for the clock's release and the
                            # receipt observer. Preserve the admission error.
                            logger.exception("Failed to revoke an unreturned arm path")
                        else:
                            self._plans.pop(key, None)
                    raise
            except DeviceStateError as error:
                raise StateError(str(error)) from error
            except TransportValidationError as error:
                raise ValidationError(str(error)) from error
            except TransportTimeoutError as error:
                raise TimeoutError(str(error)) from error
            except (DeviceFaultError, TransportError) as error:
                raise CANError(str(error)) from error
            if accepted is False:
                # The native motion owner was cancelled before admission.
                del self._plans[key]
                return None
            dispatcher._last_target_receipt = receipt
            self._drain()
            return receipt

    def submit(self, targets):
        point = tuple(targets)
        return self._submit(
            (point,), lambda key: self.driver.submit(key, _encode(point))
        )

    def submit_path(self, path, motors, interval_s, limits, clock):
        def revoke(key):
            self.driver.cancel_stream(key)
            clock.clear_stream(key)

        with self.dispatcher._target_lock:
            receipt = self._submit(
                (),
                lambda key: path.submit_owned(
                    clock, self.dispatcher._device, key, interval_s, limits
                ),
                frame_count=len(path) * len(motors),
                path=(path, tuple(motors), {}),
                revoke=revoke,
            )
            if receipt is not None:
                try:
                    self.dispatcher._cancel_unstarted_latest_position()
                except BaseException:
                    clock.clear_stream(id(receipt))
                    self.cancel_stream(receipt)
                    raise
            return receipt

    def submit_stream(self, waypoints, interval_s, positions, limits, *, total=None):
        points = tuple(map(tuple, waypoints))
        frames = [_encode(row) for row in points]
        final = total is None or len(points) == total

        def submit(key):
            args = key, frames, interval_s, positions, limits
            if final:
                self.driver.stream(*args)
            else:
                self.driver.stream(*args, False)

        with self.dispatcher._target_lock:
            receipt = self._submit(
                points,
                submit,
                frame_count=None if final else total * len(points[0]),
            )
            self.dispatcher._cancel_unstarted_latest_position()
            return receipt

    def extend_stream(self, receipt, offset, points, positions, final):
        frames = [_encode(row) for row in points]
        key = id(receipt)
        with self._lock:
            if key in self._plans and self.driver.extend_stream(
                key, frames, positions, final
            ):
                self._plans[key][1].update(enumerate(points, offset))
            self._drain()

    @property
    def last_rest_s(self):
        return self.driver.rest()

    def set_age_limit(self, age):
        self.driver.age(None if age is None else microseconds(age))

    def cancel_stream(self, receipt):
        """Revoke one path and publish its terminal event before returning."""
        with self._lock:
            self.driver.cancel_stream(id(receipt))
            self._drain(StateError("Scheduled position target cancelled"))

    def cancel(self, error=None, *, queued=True, slots_only=False):
        with self._lock:
            self.driver.cancel(queued, slots_only)
            self._drain(error)

    def pause(self, paused, held, error=None):
        with self._lock:
            self.driver.pause(paused, set(held))
            self._drain(error)

    @contextmanager
    def direct(self, targets):
        """Fence native watchdog admission around the existing direct send."""
        self.dispatcher._require_running()
        frames = _encode(targets)
        holding = self.dispatcher._hold_owner == threading.get_ident()
        options = {
            "_submit": partial(
                self.driver.submit_direct, [mid for mid, _ in frames], holding
            )
        }
        with self._lock:
            try:
                self.driver.before_direct()
            except DeviceStateError as error:
                raise StateError(str(error)) from error
            except (DeviceFaultError, TransportError) as error:
                raise CANError(str(error)) from error
        try:
            with self._lock:
                self._drain()
                yield options
        except BaseException:
            self.driver.after_direct([], None)
            raise
        else:
            self.driver.after_direct(
                frames, self.dispatcher._last_target_receipt.ticket
            )

    def stop(self, error):
        with self._lock:
            self.driver.stop()
            self._drain(error)
            self.dispatcher._transport._cycle_notify = None
            self._monitors.clear()
