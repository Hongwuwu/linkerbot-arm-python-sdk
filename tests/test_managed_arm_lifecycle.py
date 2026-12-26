"""Arm constructors on the high-level native connection backend."""

import importlib
import threading

import pytest
from linkerbot_transport import TransportState, native

from linkerbot_arm import PollingPlan
from linkerbot_arm._transport import can as managed
from linkerbot_arm.exceptions import CANError

from . import test_arm_transport_lifecycle as lifecycle

constructed_arm = lifecycle.constructed_arm


@pytest.fixture
def connections(constructed_arm, monkeypatch):
    opened = []
    factory = native.NativeDevice

    def create(*args, **kwargs):
        connection = factory(*args, **kwargs)
        opened.append(connection)
        return connection

    monkeypatch.setattr(native, "NativeDevice", create)
    yield opened
    for connection in opened:
        connection.close()


@pytest.mark.parametrize("side", ["left", "right"])
def test_high_backend_constructor_and_context_manager(
    constructed_arm, connections, side
):
    _, construct, _ = constructed_arm
    arm = construct(side)
    dispatcher = arm._can_dispatcher
    try:
        assert isinstance(dispatcher, managed.ManagedCANDispatcher)
        assert connections[0].get_health().state is TransportState.OPEN
        assert arm.can_interface is connections[0].can_interface
        assert len(arm._motors) == 7
        with pytest.raises(ValueError, match="application error"):
            with arm:
                raise ValueError("application error")
        assert connections[0].get_health().state is TransportState.CLOSED
        assert not dispatcher._recv_thread.is_alive()
        arm.close()
    finally:
        dispatcher.stop()


def test_two_arm_connections_have_independent_lifecycles(constructed_arm, connections):
    _, construct, _ = constructed_arm
    with construct("left"):
        with construct("right") as arm:
            assert isinstance(arm._can_dispatcher, managed.ManagedCANDispatcher)
            assert arm.can_interface is connections[1].can_interface
            assert connections[1].get_health().state is TransportState.OPEN
        assert connections[1].get_health().state is TransportState.CLOSED
        assert connections[0].get_health().state is TransportState.OPEN
    assert connections[0].get_health().state is TransportState.CLOSED


def test_open_failure_propagates_without_dispatcher_fallback(
    constructed_arm, connections, monkeypatch
):
    _, construct, events = constructed_arm

    def fail_open(**kwargs):
        raise OSError("cannot open managed connection")

    monkeypatch.setattr(native, "open_bus", fail_open)
    before = set(threading.enumerate())
    with pytest.raises(CANError, match="cannot open managed connection"):
        construct("left")
    assert len(connections) == 1
    assert connections[0]._session is None
    assert connections[0]._thread is None
    assert events == []
    assert not set(threading.enumerate()) - before


@pytest.mark.parametrize("failure", ["kinematics", "initial_state"])
def test_constructor_failure_releases_created_connection(
    constructed_arm, connections, monkeypatch, failure
):
    cls, construct, _ = constructed_arm
    module = importlib.import_module(cls.__module__)

    def fail(*args, **kwargs):
        raise ValueError("initialization failed")

    if failure == "kinematics":
        from linkerbot_arm.arm.kinetix import ArmKinetix

        monkeypatch.setattr(ArmKinetix, "from_builtin", fail)
    else:
        motor = getattr(
            module,
            "A7Motor",
            getattr(module, "A7liteMotor", getattr(module, "H75Motor", None)),
        )
        monkeypatch.setattr(motor, "read_initial_state", fail)
    before = set(threading.enumerate())
    with pytest.raises(ValueError, match="initialization failed"):
        construct("left")
    assert connections[0].get_health().state is TransportState.CLOSED
    assert not set(threading.enumerate()) - before


def disconnect(driver, reason):
    def fail(**kwargs):
        raise OSError(reason)

    driver._bus.recv = fail


def test_fault_cancels_motion_stops_polling_and_close_remains_available(
    constructed_arm, connections, virtual_drivers
):
    _, construct, _ = constructed_arm
    arm = construct("left")
    adapter = arm._can_dispatcher
    arm.start_polling(PollingPlan(joint_state_hz=300))
    arm._motion_timer.start(60)
    disconnect(
        virtual_drivers[adapter.can_interface.interface_name], "bus disconnected"
    )
    adapter._recv_thread.join(2)
    try:
        assert not adapter._recv_thread.is_alive()
        assert arm._closed
        assert not arm.is_moving()
        assert not getattr(arm, "_polling", False)
        assert isinstance(arm._bus_error, CANError)
        assert connections[0].get_health().state is TransportState.CLOSED
        arm.close()
        with pytest.raises(CANError, match="bus disconnected"):
            adapter.send(None)
    finally:
        adapter.stop()
        arm._motion_timer.cancel()


def test_fault_during_initial_state_cannot_return_a_healthy_arm(
    constructed_arm, connections, monkeypatch, virtual_drivers
):
    cls, construct, _ = constructed_arm
    module = importlib.import_module(cls.__module__)
    motor = getattr(
        module,
        "A7Motor",
        getattr(module, "A7liteMotor", getattr(module, "H75Motor", None)),
    )

    def fail_during_read(self):
        connection = connections[0]
        if connection.get_health().state is TransportState.OPEN:
            disconnect(
                virtual_drivers[connection.can_interface.interface_name],
                "startup disconnected",
            )
            self._dispatcher._recv_thread.join(2)
            assert not self._dispatcher._recv_thread.is_alive()

    monkeypatch.setattr(motor, "read_initial_state", fail_during_read)
    with pytest.raises(CANError, match="startup disconnected"):
        construct("left")
    assert connections[0].get_health().state is TransportState.CLOSED
