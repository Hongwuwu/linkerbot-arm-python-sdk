import threading
from unittest.mock import Mock

import pytest
from linkerbot_transport import _native
from linkerbot_transport.canfd import ctypes_backend as transport_backend
from linkerbot_transport.errors import TransportError

from linkerbot_arm.comm.canfd import CANFDConfigOptions, CANFDMessage
from linkerbot_arm.comm.canfd import ctypes_backend as backend
from linkerbot_arm.exceptions import CANError, ValidationError


@pytest.fixture
def simulated_vendor(monkeypatch):
    """Use the real C++ dispatcher, replacing only its hardware selection."""
    raw = _native.RawCAN

    def open_raw(driver, endpoint, bitrate, own, options, fd, data_bitrate):
        assert driver == "minicanfd"
        assert fd
        return raw("fake", endpoint, bitrate, own, {}, fd, data_bitrate)

    monkeypatch.setattr(_native, "RawCAN", open_raw)


def test_concurrent_close_releases_native_receive_and_keeps_arm_errors(
    simulated_vendor,
):
    interface = backend.CANFDInterface()
    entered = threading.Event()
    errors = []

    def receive():
        entered.set()
        try:
            interface.receive(timeout_ms=10000)
        except Exception as error:
            errors.append(error)

    reader = threading.Thread(target=receive)
    reader.start()
    assert entered.wait(1)
    closers = [threading.Thread(target=interface.close) for _ in range(2)]
    for thread in closers:
        thread.start()
    for thread in [reader, *closers]:
        thread.join(timeout=1)
        assert not thread.is_alive()
    assert all(type(error) is CANError for error in errors)
    with pytest.raises(CANError):
        interface.send(CANFDMessage(1, b"closed"))
    with pytest.raises(CANError):
        interface.receive()


@pytest.mark.parametrize(
    "operation,native_method",
    [
        ("send", "write"),
        ("send_batch", "write_batch"),
        ("receive", "receive"),
        ("read_dev_info", "read_dev_info"),
    ],
)
def test_vendor_failures_keep_arm_error_type(monkeypatch, operation, native_method):
    raw = Mock()
    monkeypatch.setattr(_native, "RawCAN", lambda *args: raw)
    getattr(raw, native_method).side_effect = TransportError("vendor error")
    message = CANFDMessage(1, b"x")
    args = {"send": (message,), "send_batch": ([message, message],)}
    with backend.CANFDInterface() as interface:
        with pytest.raises(CANError, match="vendor error") as caught:
            getattr(interface, operation)(*args.get(operation, ()))
        assert type(caught.value) is CANError
    raw.close.assert_called_once_with()


@pytest.mark.parametrize("operation", ["send", "send_batch", "receive"])
def test_vendor_input_validation_keeps_arm_error_type(simulated_vendor, operation):
    message = CANFDMessage(1, b"x")
    args = {"send": (message,), "send_batch": ([message, message],)}
    with backend.CANFDInterface() as interface:
        with pytest.raises(ValidationError) as caught:
            getattr(interface, operation)(*args.get(operation, ()), timeout_ms=-1)
        assert type(caught.value) is ValidationError


@pytest.mark.parametrize("stage", ["CAN_CloseDevice", "LibCANbus_Exit"])
def test_vendor_close_failure_keeps_native_handle_for_retry(monkeypatch, stage):
    raw = Mock()
    raw.close.side_effect = [TransportError(stage), None]
    factory = Mock(return_value=raw)
    monkeypatch.setattr(_native, "RawCAN", factory)
    interface = backend.CANFDInterface()
    with pytest.raises(CANError, match=stage):
        interface.close()
    interface.close()
    assert raw.close.call_count == 2
    factory.assert_called_once()


def test_vendor_messages_and_config_keep_arm_identity(simulated_vendor):
    import pickle

    with backend.CANFDInterface() as interface:
        message = CANFDMessage(0x123, b"payload", frame_type=4)
        interface.send_batch([message, message])
        restored = interface.receive(timeout_ms=1000)
        if len(restored) == 1:
            restored.extend(interface.receive(timeout_ms=1000))
        assert len(restored) == 2
        assert all(
            (frame.arbitration_id, frame.data, frame.frame_type)
            == (message.arbitration_id, message.data, message.frame_type)
            for frame in restored
        )
        assert type(restored[0]) is CANFDMessage
        assert type(interface.config) is CANFDConfigOptions
        assert pickle.loads(pickle.dumps(restored)) == restored
        assert backend.CanFDMsg is transport_backend.CanFDMsg
        assert backend.CanFDConfig is transport_backend.CanFDConfig
        assert backend.DevInfo is transport_backend.DevInfo


def test_socketcan_models_errors_and_retryable_shutdown(monkeypatch, caplog):
    from unittest.mock import Mock

    import can
    from linkerbot_transport.canfd import socketcan_backend as transport_socket

    from linkerbot_arm.comm.canfd import SocketCANFDBackend

    bus = Mock()
    monkeypatch.setattr(
        transport_socket,
        "_read_link_state",
        lambda channel: transport_socket._LinkState(
            kind="can", up=True, fd=True, bitrate=1000000, data_bitrate=5000000
        ),
    )
    monkeypatch.setattr(
        "linkerbot_transport.canfd.python_can_backend.open_bus", lambda **kw: bus
    )
    interface = SocketCANFDBackend("vcan-test")
    bus.recv.side_effect = [
        can.Message(arbitration_id=1, data=b"payload", is_extended_id=True, is_fd=True),
        None,
    ]
    messages = interface.receive()
    assert messages == [CANFDMessage(1, b"payload", frame_type=4, timestamp=0)]
    assert type(messages[0]) is CANFDMessage
    bus.send.side_effect = can.CanError("send failed")
    with pytest.raises(CANError):
        interface.send(messages[0])
    with pytest.raises(ValidationError):
        interface.send(messages[0], timeout_ms=-1)
    bus.shutdown.side_effect = OSError("shutdown failed")
    interface.close()
    interface.close()
    assert bus.shutdown.call_count == 2
    assert "close can be retried" in caplog.text
    with pytest.raises(CANError):
        interface.receive()
    with pytest.raises(CANError):
        interface.send(messages[0])
    from linkerbot_transport.canfd.python_can_backend import PythonCANFDBackend
    from linkerbot_transport.errors import TransportError

    replacement = None
    try:
        with pytest.raises(TransportError, match="different settings"):
            PythonCANFDBackend("vcan-test", "socketcan", bitrate=500000)
        bus.shutdown.side_effect = None
        interface.close()
        interface.close()
        assert bus.shutdown.call_count == 3
        replacement = PythonCANFDBackend("vcan-test", "socketcan", bitrate=500000)
    finally:
        interface.close()
        if replacement is not None:
            replacement.close()


def test_socketcan_deferred_receive_error_preserves_arm_frames(monkeypatch):
    from unittest.mock import Mock

    import can
    from linkerbot_transport.canfd import socketcan_backend as transport_socket

    from linkerbot_arm.comm.canfd import SocketCANFDBackend

    bus = Mock()
    monkeypatch.setattr(
        "linkerbot_transport.canfd.python_can_backend.open_bus", lambda **kw: bus
    )
    monkeypatch.setattr(
        transport_socket,
        "_read_link_state",
        lambda channel: transport_socket._LinkState(
            kind="can", up=True, fd=True, bitrate=1000000, data_bitrate=5000000
        ),
    )
    interface = SocketCANFDBackend("deferred-frame-test")
    try:
        bus.recv.side_effect = [
            can.Message(
                arbitration_id=1,
                data=b"valid",
                is_extended_id=True,
                is_fd=True,
                timestamp=0.125,
            ),
            can.CanError("receive failed"),
            None,
        ]
        frames = interface.receive()
        assert frames == [CANFDMessage(1, b"valid", frame_type=4, timestamp=125000)]
        assert type(frames[0]) is CANFDMessage
        with pytest.raises(CANError, match="receive failed"):
            interface.receive()
        assert bus.recv.call_count == 2
        assert interface.receive() == []
    finally:
        interface.close()
