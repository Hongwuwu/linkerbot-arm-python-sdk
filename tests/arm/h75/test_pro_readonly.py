"""Exercise the installed native reader against actual classic CAN frames."""

import math
import threading
from concurrent.futures import ThreadPoolExecutor
from types import SimpleNamespace
from uuid import uuid4

import can
import pytest

from linkerbot_arm import ArmSnapshot, H75Pro, PollingPlan, TimeoutError
from linkerbot_arm.exceptions import CANError, StateError

pytestmark = pytest.mark.usefixtures("native_cycle_timer")


@pytest.mark.parametrize("partial", [False, True])
def test_missing_native_pro_support_fails_before_opening_can(monkeypatch, partial):
    from linkerbot_arm.arm.h75 import pro

    if partial:
        # A pre-release build may know the model but lack emergency_stop.
        monkeypatch.setattr(
            pro._native,
            "ArmDevice",
            SimpleNamespace(pro_snapshot=True, resume=True, is_software_stopped=True),
        )
    else:
        monkeypatch.setattr(
            pro.protocol.native, "models", lambda: ["a7", "a7lite", "p7", "h75"]
        )
    monkeypatch.setattr(pro, "CANTransport", lambda *_: pytest.fail("CAN opened"))
    with pytest.raises(StateError, match="linkerbot-transport"):
        H75Pro("left", "can0")


@pytest.mark.parametrize(("side", "first"), [("left", 61), ("right", 51)])
def test_pro_virtual_can(side, first):
    channel = f"h75-pro-{uuid4()}"
    commands = []
    done = threading.Event()
    drop_last = threading.Event()
    auxiliary_ready = threading.Event()
    last = first + 6

    def motor():
        delayed = {0x94, 0x60}
        current_samples = [0] * 7
        while not done.is_set():
            frame = peer.recv(timeout=0.025)
            if frame is None:
                continue
            commands.append(frame)
            if len(frame.data) != 1 or frame.is_extended_id or frame.is_fd:
                continue
            if drop_last.is_set() and frame.arbitration_id == last:
                continue
            opcode = frame.data[0]
            if frame.arbitration_id == last and opcode in delayed:
                delayed.remove(opcode)
                continue  # An adapter may withhold a final reply until another read.
            payload = {
                0x94: b"\xff\x00\x00\xe0\x00\x20\x00",
                0x06: b"\xff\x00\x00\x00",
                0x04: b"\x00\x40\x00\x00",
                0x2B: b"\x00",
                0x55: b"\x01",
                0x45: b"\xc0\x00",
                0x53: b"\x2d\x00",
                0x5F: b"\x18\x00",
                0x60: b"\x21\x00",
                0xFF: b"\x00\x00\xab\x00",
            }.get(opcode)
            if payload is not None:
                peer.send(
                    can.Message(
                        arbitration_id=frame.arbitration_id,
                        data=bytes([opcode]) + payload,
                        is_extended_id=False,
                    )
                )
                if opcode == 0x04:
                    current_samples[frame.arbitration_id - first] += 1
                    if min(current_samples) >= 2:
                        auxiliary_ready.set()

    with (
        can.Bus(interface="virtual", channel=channel) as peer,
        H75Pro(side, channel, "virtual") as arm,
    ):
        assert (
            peer.recv(timeout=0.01) is None
        )  # Opening has no handshake or state writes.
        worker = threading.Thread(target=motor)
        worker.start()
        try:
            empty = arm.get_snapshot()
            assert isinstance(empty, ArmSnapshot) and empty.angles is None
            assert arm.wait_for_snapshot(empty, timeout=0.015) is empty
            assert not commands
            feedback = arm.read_feedback()
            assert feedback.motor_turns == (-1.0,) * 7
            assert feedback.velocity_fractions == (-0.5,) * 7
            assert feedback.currents_a == (22.5,) * 7
            cached = arm.get_snapshot()
            expected = [-math.tau / 100] * 7
            assert cached.angles == pytest.approx(expected)
            assert cached.measured_speeds == pytest.approx([-math.pi] * 7)
            assert cached.currents == feedback.currents_a and cached.torques is None
            assert cached.is_fresh(0.5)
            assert arm.get_angles() == pytest.approx(expected)
            arm.set_calibration(motor_turns_per_joint_turn=[-100] * 7)
            mapped = arm.get_snapshot()
            assert mapped.angles == pytest.approx([-q for q in expected])
            assert mapped.captured_at == cached.captured_at
            assert arm.get_velocities() == pytest.approx([math.pi] * 7)
            arm.set_calibration(motor_zero_turns=[0.0, -1.0, 0, 0, 0, 0, 0])
            expected[1] = 0.0
            assert arm.get_angles() == pytest.approx([-q for q in expected])
            diagnostics = arm.get_diagnostics()
            assert tuple(x.motor_id for x in diagnostics) == tuple(
                range(first, last + 1)
            )
            for axis in diagnostics:
                assert (axis.enabled, axis.mode) == (False, 1)
                assert (axis.bus_voltage_v, axis.current_full_scale_a) == (48, 45)
                assert (axis.motor_temperature_c, axis.driver_temperature_c) == (24, 33)
                assert axis.alarm_payload == b"\x00\x00\xab\x00"
            # An independent current sweep must be visible without a new
            # position/velocity sample or another full diagnostic sweep.
            arm.start_polling(PollingPlan(current_hz=50, temperature_hz=20))
            assert auxiliary_ready.wait(0.5)
            before = len(commands)
            assert arm.get_currents() == [11.25] * 7
            assert arm.get_temperatures() == [24.0] * 7
            assert all(frame.data[0] in (0x04, 0x5F) for frame in commands[before:])
            arm.start_polling(
                PollingPlan(joint_state_hz=40, current_hz=50, temperature_hz=20)
            )
            for _ in range(4):
                previous = arm.get_snapshot()
                sample = arm.wait_for_snapshot(previous, timeout=0.25)
                assert sample.snapshot_sequence > previous.snapshot_sequence
                assert sample.connection_generation == previous.connection_generation
            arm.stop_polling()
            drop_last.set()
            with pytest.raises(TimeoutError):
                arm.read_feedback(timeout_s=0.08)
            with pytest.raises(TimeoutError):
                arm.get_diagnostics(timeout_s=0.08)
        finally:
            done.set()
            worker.join(timeout=1)
    assert not arm.get_snapshot().connected
    with pytest.raises(StateError):
        arm.read_feedback()
    assert not worker.is_alive()
    assert commands and all(
        len(frame.data) == 1
        and not frame.is_extended_id
        and not frame.is_fd
        and first <= frame.arbitration_id <= last
        and frame.data[0]
        in {0x94, 0x06, 0x04, 0x2B, 0x55, 0x45, 0x53, 0x5F, 0x60, 0xFF}
        for frame in commands
    )


@pytest.mark.parametrize("operation", ["read_feedback", "get_diagnostics"])
def test_pro_stop_interrupts_unanswered_queries(operation):
    channel = f"pro-interrupt-{uuid4()}"
    with (
        can.Bus(interface="virtual", channel=channel) as peer,
        H75Pro("right", channel, "virtual") as arm,
        ThreadPoolExecutor(1) as calls,
    ):
        pending = calls.submit(getattr(arm, operation), timeout_s=5)
        assert peer.recv(timeout=1) is not None
        arm.stop(timeout_s=1)
        with pytest.raises(CANError):
            pending.result(timeout=1)
        # The arm never held control, so stopping must not change drive state.
        while (message := peer.recv(timeout=0.01)) is not None:
            assert len(message.data) == 1


def test_pro_close_wakes_snapshot_waiters():
    with (
        H75Pro("left", f"pro-wait-{uuid4()}", "virtual") as arm,
        ThreadPoolExecutor(2) as calls,
    ):
        previous = arm.get_snapshot()
        waiters = [calls.submit(arm.wait_for_snapshot, previous, 5) for _ in range(2)]
        arm.close()
        for future in waiters:
            result = future.result(timeout=1)
            assert not result.connected and result.angles is None


def test_pro_kinematics_uses_the_correct_shoulder_chain():
    pytest.importorskip("pinocchio")
    # Reference poses from the site's two 7axis_two_Narm chains, before the
    # viewer's mounting rotation. A nonzero pose exposes wrist axis reversals.
    angles = [0.1, 0.1, 0.5, -0.4, 0.2, -0.1, 0.2]
    for side, j2, pose in (
        (
            "left",
            (-0.27925268031909273, 3.141592653589793),
            [
                0.069530475,
                -0.590473021,
                -0.044932460,
                2.643587028,
                -0.771255847,
                0.911538736,
            ],
        ),
        (
            "right",
            (-3.141592653589793, 0.27925268031909273),
            [
                -0.017061945,
                -0.593628278,
                -0.027039559,
                -2.433388986,
                -0.787673480,
                -1.295628925,
            ],
        ),
    ):
        with H75Pro(side, f"h75-pro-kinematics-{uuid4()}", "virtual") as arm:
            model = arm.get_kinematics()
            assert model.side == side
            limits = model.get_joint_limits()
            assert len(limits) == 7
            assert limits[1] == pytest.approx(j2)
            assert model.forward_kinematics(angles).to_list() == pytest.approx(
                pose, abs=1e-7
            )
