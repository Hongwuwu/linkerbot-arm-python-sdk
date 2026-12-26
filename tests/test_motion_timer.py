"""Tests for MotionTimer."""

import math
import threading
import time

import pytest

from linkerbot_arm.exceptions import StateError
from linkerbot_arm.motion_timer import MotionTimer


class TestMotionTimer:
    def test_reset_wakes_an_existing_waiter_without_a_timer_thread(self, monkeypatch):
        monkeypatch.setattr(
            threading, "Timer", lambda *_: pytest.fail("Python timer started")
        )
        timer = MotionTimer()
        waiting = threading.Event()
        finished = []

        def wait():
            waiting.set()
            finished.append(timer.wait_done(timeout=1))

        timer.start(60)
        thread = threading.Thread(target=wait)
        thread.start()
        try:
            assert waiting.wait(1)
            timer.start(0)
            thread.join(1)
            assert finished == [True]
        finally:
            timer.cancel()
            thread.join(1)

    def test_point_handoff_cannot_lose_ownership_or_clear_stop(self):
        timer = MotionTimer()
        with timer._stream_scope():
            timer._event.handoff(60)
            timer.cancel()
            assert timer.is_moving()
            with pytest.raises(StateError, match="still planning"):
                timer.start(1)
        assert timer.wait_done(0) and not timer.is_moving()
        timer._plan_and_start(lambda: 0, lambda _: 0, lambda _: None)
        assert timer.wait_done(0) and not timer.is_moving()

    def test_initially_not_moving(self):
        timer = MotionTimer()
        assert not timer.is_moving()

    def test_start_sets_moving(self):
        timer = MotionTimer()
        timer.start(1.0)
        assert timer.is_moving()
        timer.cancel()

    def test_auto_completes_after_duration(self):
        timer = MotionTimer()
        timer.start(0.1)
        assert timer.is_moving()
        time.sleep(0.2)
        assert not timer.is_moving()

    def test_wait_done_blocks_until_complete(self):
        timer = MotionTimer()
        timer.start(0.1)
        result = timer.wait_done(timeout=1.0)
        assert result is True
        assert not timer.is_moving()

    def test_wait_done_returns_false_on_timeout(self):
        timer = MotionTimer()
        timer.start(5.0)
        result = timer.wait_done(timeout=0.05)
        assert result is False
        assert timer.is_moving()
        timer.cancel()

    def test_cancel_stops_immediately(self):
        timer = MotionTimer()
        timer.start(5.0)
        assert timer.is_moving()
        timer.cancel()
        assert not timer.is_moving()

    def test_reset_extends_duration(self):
        timer = MotionTimer()
        timer.start(0.1)
        time.sleep(0.05)
        # reset with a longer duration before the first one expires
        timer.start(0.2)
        time.sleep(0.1)
        # original 0.1s would have expired, but reset extended it
        assert timer.is_moving()
        timer.wait_done(timeout=1.0)
        assert not timer.is_moving()

    def test_reset_during_motion(self):
        timer = MotionTimer()
        timer.start(0.1)
        assert timer.is_moving()
        timer.start(0.1)
        assert timer.is_moving()
        timer.wait_done(timeout=1.0)
        assert not timer.is_moving()

    def test_start_after_completed(self):
        timer = MotionTimer()
        timer.start(0.05)
        time.sleep(0.1)
        assert not timer.is_moving()
        # start again
        timer.start(0.05)
        assert timer.is_moving()
        timer.wait_done(timeout=1.0)
        assert not timer.is_moving()

    def test_cancel_when_not_moving_is_noop(self):
        timer = MotionTimer()
        timer.cancel()  # should not raise
        assert not timer.is_moving()

    def test_wait_done_when_not_moving_returns_immediately(self):
        timer = MotionTimer()
        start = time.monotonic()
        result = timer.wait_done(timeout=5.0)
        elapsed = time.monotonic() - start
        assert result is True
        assert elapsed < 0.1

    @pytest.mark.parametrize("duration", [-1.0, math.inf, math.nan, True, "1"])
    def test_start_rejects_invalid_duration(self, duration: object):
        timer = MotionTimer()

        with pytest.raises(ValueError, match="finite, non-negative"):
            timer.start(duration)  # ty: ignore[invalid-argument-type]

    @pytest.mark.parametrize("timeout", [-1.0, math.inf, math.nan, True, "1"])
    def test_wait_done_rejects_invalid_timeout(self, timeout: object):
        timer = MotionTimer()

        with pytest.raises(ValueError, match="finite, non-negative"):
            timer.wait_done(timeout=timeout)  # ty: ignore[invalid-argument-type]

    def test_cancelled_stream_owns_cleanup_until_scope_exits(self):
        timer = MotionTimer()
        with timer._stream_scope():
            timer.cancel()
            assert timer.wait_done(0)
            assert not timer._event.wait_released(0)
        assert timer._event.wait_released(0)
