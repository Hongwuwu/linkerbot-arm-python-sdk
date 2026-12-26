"""Native session lifecycle with real virtual CAN and fake motors."""

import importlib
import sys
import threading
import types
import uuid
from contextlib import ExitStack

import pytest
from can.interfaces.virtual import VirtualBus

from linkerbot_arm import A7, H75, P7, A7lite, PollingPlan
from linkerbot_arm._transport.can import ManagedCANDispatcher
from linkerbot_arm.arm.a7_lite.motor import A7liteMotor
from linkerbot_arm.exceptions import CANError
from tests.test_native_lite import feedback


@pytest.fixture(params=[A7, A7lite, P7, H75])
def constructed_arm(request, monkeypatch, virtual_drivers):
    cls = request.param
    module = importlib.import_module(cls.__module__)
    events = []
    dispatchers = []
    peers = ExitStack()

    initialize = ManagedCANDispatcher.__init__

    def open_dispatcher(dispatcher, name, backend, *args, **kwargs):
        initialize(dispatcher, name, backend, *args, **kwargs)
        events.append(("open", name, backend))
        dispatchers.append(dispatcher)
        if cls is A7lite:
            peer = peers.enter_context(VirtualBus(channel=name))
            bus = virtual_drivers[name]._bus
            send = bus.send

            def respond(message, *args, **kwargs):
                result = send(message, *args, **kwargs)
                if message.arbitration_id >> 24 == 24:
                    mid = message.arbitration_id & 255
                    events.append(("report_off", mid))
                    peer.send(feedback(mid))
                return result

            monkeypatch.setattr(bus, "send", respond)
        stop = dispatcher.stop

        def tracked_stop():
            events.append(("close_bus",))
            stop()

        monkeypatch.setattr(dispatcher, "stop", tracked_stop)

    def motor_type(kind):
        base = A7liteMotor if kind == "A7liteMotor" else object

        class FakeMotor(base):
            def __init__(self, id, dispatcher, **kwargs):
                if base is A7liteMotor:
                    super().__init__(id, dispatcher)
                else:
                    self._id = id
                    self._dispatcher = dispatcher
                self.kind = kind
                events.append(("motor", id, kind))

            def check_alive(self, timeout_s=0.02):
                events.append(("check", self._id))
                return True

            def read_initial_state(self):
                events.append(("initial", self._id))

            def ensure_ptm_mode(self, timeout_s=0.2):
                events.append(("ptm", self._id))

            def has_initial_data(self):
                events.append(("has_initial", self._id))
                return True

            def _probe_state_query(self):
                events.append(("probe_fa", self._id))

            def start_polling(self, intervals, *, combined_interval_s=None):
                if combined_interval_s is not None:
                    events.append(("combined_interval", self._id, combined_interval_s))
                events.append(("poll", self._id, intervals))

            def _start_polling(self, intervals, combined_interval_s):
                self.start_polling(intervals, combined_interval_s=combined_interval_s)

            def _start_planned_polling(self, interval_s):
                events.append(("wrist_poll", self._id, interval_s))

            def stop_polling(self):
                events.append(("stop_poll", self._id))

            def start_reporting(self):
                events.append(("report", self._id))

        return FakeMotor

    def from_builtin(model, side, **kwargs):
        events.append(("kinematics", model, side, kwargs))
        return object()

    # Avoid importing Pinocchio in the minimum-dependency environment.
    kinetix = types.ModuleType("linkerbot_arm.arm.kinetix")
    kinetix.ArmKinetix = types.SimpleNamespace(from_builtin=from_builtin)
    monkeypatch.setitem(sys.modules, kinetix.__name__, kinetix)
    monkeypatch.setattr(ManagedCANDispatcher, "__init__", open_dispatcher)
    for name in ("A7Motor", "A7liteMotor", "MotorV2", "H75Motor"):
        if hasattr(module, name):
            monkeypatch.setattr(module, name, motor_type(name))

    if cls is A7lite:
        # Fake motors have no drive replies. Keep this fixture focused on
        # constructor cleanup and callback ordering; native startup has its
        # own end-to-end virtual CAN coverage.
        def initialize_test_motors(arm):
            arm._can_dispatcher._start_receiver()
            for motor in arm._motors:
                motor.check_alive()
            for motor in arm._motors:
                motor.read_initial_state()

        monkeypatch.setattr(cls, "_initialize_native", initialize_test_motors)

    else:

        def initialize_test_motors(arm, prepare_wrists=None):
            arm._can_dispatcher._start_receiver()
            for motor in arm._motors:
                motor.check_alive()
            if prepare_wrists:
                prepare_wrists()
            for motor in arm._motors:
                motor.read_initial_state()
            for motor in arm._motors:
                motor.has_initial_data()
            if prepare_wrists:
                for motor in arm._motors[5:]:
                    motor._probe_state_query()

        monkeypatch.setattr(module, "initialize_scalar", initialize_test_motors)

    def construct(side):
        arm = cls(side, "arm-lifecycle-" + uuid.uuid4().hex, "virtual")
        monkeypatch.setattr(
            arm._motion_timer, "wait_done", lambda: events.append(("wait_motion",))
        )
        return arm

    with peers:
        yield cls, construct, events
        for dispatcher in dispatchers:
            dispatcher.stop()


@pytest.mark.parametrize("side,first_id", [("left", 61), ("right", 51)])
def test_constructor_and_normal_close_order(constructed_arm, side, first_id):
    cls, construct, events = constructed_arm
    arm = construct(side)
    ids = list(range(first_id, first_id + 7))
    assert [m._id for m in arm._motors] == ids
    assert all(m._dispatcher is arm._can_dispatcher for m in arm._motors)
    assert isinstance(arm._can_dispatcher, ManagedCANDispatcher)
    assert arm.can_interface is arm._can_dispatcher.can_interface
    assert arm._closed is False
    if cls is A7lite:
        assert arm.control_modes is None
    else:
        assert arm._control_mode is None
    kinds = (
        ["H75Motor"] * 7
        if cls is H75
        else (["A7liteMotor"] * 7 if cls is A7lite else ["A7Motor"] * 7)
    )
    if cls is P7:
        kinds[5:] = ["MotorV2"] * 2
    assert events[0] == ("open", arm.can_interface.interface_name, "virtual")
    assert events[1:8] == [("motor", id, kind) for id, kind in zip(ids, kinds)]
    model = {A7: "a7", A7lite: "a7_lite", P7: "p7", H75: "h75"}[cls]
    assert events[8] == (
        "kinematics",
        model,
        side,
        {"tcp_offset": [0.0] * 3, "world_frame": "urdf"},
    )
    expected = [("check", id) for id in ids]
    if cls is P7:
        expected += [("ptm", id) for id in ids[5:]]
    expected += [("initial", id) for id in ids]
    if cls is not A7lite:
        expected += [("has_initial", id) for id in ids]
    if cls is P7:
        expected += [("probe_fa", id) for id in ids[5:]]
    assert events[9:] == expected
    assert not arm._polling

    events.clear()
    arm.start_polling(PollingPlan(joint_state_hz=400, temperature_hz=1))
    assert arm._polling
    if cls is A7lite:
        assert events[:14] == [("report_off", id) for id in ids] * 2
    else:
        expected = []
        for mid in ids:
            if cls is P7 and mid in ids[5:]:
                expected.append(("wrist_poll", mid, 1 / 400))
            else:
                expected += [
                    ("combined_interval", mid, 1 / 400),
                    ("poll", mid, {0x5F: 1.0}),
                ]
        assert events == expected

    events.clear()
    assert arm.close() is None
    expected_close = [] if cls is A7lite else [("stop_poll", id) for id in ids]
    assert [event for event in events if event[0] != "report_off"] == [
        ("wait_motion",),
        *expected_close,
        ("close_bus",),
    ]
    assert arm._closed is True
    assert not arm._can_dispatcher._recv_thread.is_alive()
    events.clear()
    arm.close()
    assert events == []


def test_context_manager_closes_and_propagates_body_exception(constructed_arm):
    _, construct, events = constructed_arm
    arm = construct("left")
    with pytest.raises(ValueError, match="body failure"):
        with arm as entered:
            assert entered is arm
            raise ValueError("body failure")
    assert arm._closed
    assert events[-1] == ("close_bus",)


def test_backend_fault_still_marks_arm_closed(
    constructed_arm, monkeypatch, virtual_drivers
):
    _, construct, _ = constructed_arm
    arm = construct("left")
    error = OSError("simulated bus disconnect")
    dispatcher = arm._can_dispatcher
    bus = virtual_drivers[dispatcher.can_interface.interface_name]._bus
    fault_reported = threading.Event()
    callback = dispatcher._on_bus_error
    errors = []

    def on_error(value):
        errors.append(value)
        callback(value)
        fault_reported.set()

    def fail_recv(**kwargs):
        raise error

    monkeypatch.setattr(dispatcher, "_on_bus_error", on_error)
    monkeypatch.setattr(bus, "recv", fail_recv)
    assert fault_reported.wait(1)
    assert arm._closed is True
    assert "simulated bus disconnect" in str(arm._bus_error)
    dispatcher._fault(OSError("another error"))
    assert errors == [arm._bus_error]
    with pytest.raises(CANError, match="simulated bus disconnect"):
        dispatcher.send(None)
    arm.close()
    assert arm._resources_closed
    assert bus._is_shutdown
    assert not dispatcher._recv_thread.is_alive()
