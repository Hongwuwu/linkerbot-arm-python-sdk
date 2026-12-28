"""Offline native planning parity with installed URDFs and Pinocchio."""

import math
from itertools import product

import numpy as np
import pytest

from linkerbot_arm.arm.common import _native_planning as native
from linkerbot_arm.arm.common._joint_trajectory import plan_synchronized_joints


def test_ik_result_distinguishes_bad_input_from_nonconvergence():
    pytest.importorskip("pinocchio")
    from linkerbot_arm import ValidationError
    from linkerbot_arm.arm.kinetix import ArmKinetix

    arm = ArmKinetix.from_builtin("h75_pro", "left")
    seed = [0.0] * 7
    pose = arm.forward_kinematics(seed)
    assert arm.inverse_kinematics_result(pose, seed).is_ok()
    with pytest.raises(ValueError):
        arm.inverse_kinematics_result(pose, seed[:-1])
    with pytest.raises(ValidationError):
        arm.inverse_kinematics_result(pose, seed, tolerance=math.nan)


@pytest.mark.skipif(native.line_extent is None, reason="no native pose comparison")
def test_models_share_cartesian_thresholds_and_wrap_angles():
    from linkerbot_arm import A7, H75, P7, A7lite, Pose

    a = Pose.from_list([0, 0, 0, 0.3, -0.7, math.pi - 0.002])
    b = Pose.from_list([0.0009, 0, 0, 0.3, -0.7, -math.pi + 0.002])
    for cls in (A7, A7lite, P7, H75):
        assert cls._poses_close(a, b)
        assert not cls._poses_close(a, b, pos_tol=0.0009)
        assert not cls._poses_close(a, b, rot_tol=0.003)


@pytest.mark.skipif(native.kinematics is None, reason="no Arm C++ Eigen kernel")
@pytest.mark.parametrize("arm_type", ["a7", "a7_lite", "p7", "h75", "h75_pro"])
@pytest.mark.parametrize("side", ["left", "right"])
@pytest.mark.parametrize("world", ["urdf", "maestro"])
def test_native_world_axes_preserve_calibrated_tcp(arm_type, side, world):
    pin = pytest.importorskip("pinocchio")
    from linkerbot_arm.arm.kinetix import ArmKinetix

    arm = ArmKinetix.from_builtin(
        arm_type, side, tcp_offset=[0.01, -0.02, 0.03], world_frame=world
    )
    chain = arm._native_kinematics
    assert chain is not None
    lo, hi = np.array(arm.get_joint_limits()).T
    rng = np.random.default_rng(1041)
    data = arm._model.createData()
    for seed in rng.uniform(lo + 0.1 * (hi - lo), hi - 0.1 * (hi - lo), (3, 7)):
        goal = seed + rng.uniform(-0.02, 0.02, 7)
        # Explicit Data exercises the original Pinocchio path.
        ref_p, ref_r = arm._forward_kinematics(goal, data=data)
        actual_p, actual_r = arm._forward_kinematics(goal)
        np.testing.assert_allclose(actual_p, ref_p, atol=1e-12, rtol=0)
        np.testing.assert_allclose(actual_r, ref_r, atol=1e-12, rtol=0)
        jac = pin.computeFrameJacobian(
            arm._model,
            data,
            goal,
            arm._ee_frame_id,
            pin.ReferenceFrame.LOCAL_WORLD_ALIGNED,
        )
        np.testing.assert_allclose(
            np.asarray(chain.jacobian(goal)).T, jac, atol=1e-12, rtol=0
        )
        solved = chain.inverse(ref_p, ref_r.ravel(), seed, arm.get_joint_limits(), 1e-8)
        assert solved is not None and np.all(solved >= lo) and np.all(solved <= hi)
        p, r = arm._forward_kinematics(solved, data=data)
        assert np.linalg.norm(p - ref_p) < 1e-8
        assert np.linalg.norm(pin.log3(ref_r @ r.T)) < 1e-8


@pytest.mark.skipif(native.kinematics is None, reason="no Arm C++ Eigen kernel")
def test_scipy_retry_reuses_native_tcp_without_pinocchio_data(monkeypatch):
    pin = pytest.importorskip("pinocchio")
    from scipy import optimize

    from linkerbot_arm.arm.kinetix import ArmKinetix

    arm = ArmKinetix.from_builtin(
        "a7_lite", "right", tcp_offset=[0.01, -0.02, 0.03], world_frame="maestro"
    )
    seed = np.mean(arm.get_joint_limits(), axis=1)
    goal = seed + np.array([0.01, 0, 0.01, -0.01, 0, 0.02, -0.01])
    pose = arm.forward_kinematics(goal)
    expected = pin.computeFrameJacobian(
        arm._model,
        arm._model.createData(),
        seed,
        arm._ee_frame_id,
        pin.ReferenceFrame.LOCAL_WORLD_ALIGNED,
    )
    scipy_solver = optimize.least_squares
    calls = []

    def checked_solver(fun, q0, *, jac, **options):
        calls.append(jac(q0))
        return scipy_solver(fun, q0, jac=jac, **options)

    monkeypatch.setattr(optimize, "least_squares", checked_solver)
    monkeypatch.setattr(arm, "_model", object())
    result = arm._inverse_compat(pose, seed.tolist(), 1e-7)
    assert len(calls) == 1
    np.testing.assert_allclose(calls[0], -expected, atol=1e-12, rtol=0)
    p, r = arm._forward_kinematics(result)
    target_p, target_r = arm._forward_kinematics(goal)
    assert np.linalg.norm(target_p - p) < 1e-7
    assert np.linalg.norm(pin.log3(target_r @ r.T)) < 1e-7


@pytest.mark.parametrize("world", ["urdf", "maestro"])
@pytest.mark.parametrize(
    "model,side,goal,seed",
    [
        (
            "p7",
            "right",
            [-1.808355, -1.369662, -0.659492, -0.017441, 1.774059, -1.304217, 1.502765],
            [-0.996894, -2.077933, -1.521440, -0.898061, 2.69, -1.59, 1.59],
        ),
        (
            "a7",
            "left",
            [0.28905, 2.716485, 0.129747, 0.506218, 2.587722, -0.492666, 0.188061],
            [-0.342433, 2.600822, -0.300996, -0.21, 2.669794, -0.949294, 0.312339],
        ),
    ],
)
def test_builtin_ik_handles_blocked_joints_without_python_retry(
    monkeypatch, model, side, goal, seed, world
):
    pin = pytest.importorskip("pinocchio")
    from linkerbot_arm import Pose
    from linkerbot_arm.arm.kinetix import ArmKinetix

    arm = ArmKinetix.from_builtin(
        model, side, tcp_offset=[0.01, -0.02, 0.03], world_frame=world
    )
    monkeypatch.setattr(arm, "_inverse_compat", lambda *_: pytest.fail("Python retry"))
    pose = arm.forward_kinematics(goal)
    solved = arm.inverse_kinematics(pose, seed, tolerance=1e-6)
    assert all(
        lo <= value <= hi for value, (lo, hi) in zip(solved, arm.get_joint_limits())
    )
    data = arm._model.createData()
    p, r = arm._forward_kinematics(solved, data=data)
    expected, rotation = arm._forward_kinematics(goal, data=data)
    assert np.linalg.norm(p - expected) < 1e-6
    assert np.linalg.norm(pin.log3(rotation @ r.T)) < 1e-6
    failed = arm.inverse_kinematics_result(Pose.from_list([5.0, 0, 0, 0, 0, 0]), seed)
    assert (
        failed.joint_angles == []
        and failed.error == "Inverse kinematics failed to converge"
    )


@pytest.mark.skipif(
    native.joint_trajectory is None, reason="no Arm C++ trajectory kernel"
)
def test_csp_native_is_lazy_and_follows_asymmetric_ramps():
    start, goal = [0.0] * 7, [0.04, -0.02, 0, 0.1, -0.1, 0.005, -0.03]
    profiles = [[0.2] * 7, [1.5] * 7, [0.75] * 7]
    cancel = False

    def sequence():
        return plan_synchronized_joints(start, goal, profiles, cancelled=lambda: cancel)

    path = sequence()
    first = next(path)
    cancel = True
    assert list(path) == []
    cancel = False
    actual = list(sequence())
    assert actual[0] == first and actual[-1] == goal
    # The longest axis covers 0.1 rad in 0.7 s, accelerating for 2/15 s
    # and braking for 4/15 s. All other axes share its normalized progress.
    t = np.linspace(0, 0.7, len(actual) + 1)[1:]
    distance = np.where(
        t < 2 / 15,
        0.75 * t**2,
        np.where(t < 13 / 30, 0.2 * (t - 1 / 15), 0.1 - 0.375 * (0.7 - t) ** 2),
    )
    np.testing.assert_allclose(
        actual, np.outer(distance * 10, goal), atol=1e-14, rtol=0
    )


@pytest.mark.skipif(native.kinematics is None, reason="no Arm C++ Eigen kernel")
def test_cartesian_interpolation_matches_pinocchio_scipy_path(monkeypatch):
    pytest.importorskip("pinocchio")
    from scipy.spatial.transform import Rotation, Slerp

    from linkerbot_arm.arm.kinetix import ArmKinetix

    arm = ArmKinetix.from_builtin("a7_lite", "left", world_frame="maestro")
    q = np.mean(arm.get_joint_limits(), axis=1)
    start = arm.forward_kinematics(q.tolist())
    finish = arm.forward_kinematics((q + [0.02, -0.01, 0, 0, 0.01, 0, 0]).tolist())

    def sample():
        points = list(
            arm.plan_move_l(
                start, q.tolist(), finish, 0.05, 0.4, 0.4, 2, ik_tolerance=1e-8
            )
        )
        assert len(points) > 1 and points[-1].pose == finish
        return np.array([p.pose.to_list() + [p.duration] for p in points])

    actual = sample()
    rotations = Rotation.from_euler(
        "zyx", [start.to_list()[5:2:-1], finish.to_list()[5:2:-1]]
    )
    angle = (rotations[0].inv() * rotations[1]).magnitude()
    ramp, peak, cruise, _ = arm._trap_params(angle, 0.4, 2)
    progress = [
        arm._trap_s(t, ramp, peak, cruise, 2, angle) for t in np.cumsum(actual[:, 6])
    ]
    expected = Slerp([0.0, 1.0], rotations)(progress)
    observed = Rotation.from_euler("zyx", actual[:, 5:2:-1])
    np.testing.assert_allclose(
        observed.as_matrix(), expected.as_matrix(), atol=1e-12, rtol=0
    )
    monkeypatch.setattr(arm, "_native_kinematics", None)
    np.testing.assert_allclose(actual, sample(), atol=1e-12, rtol=0)


@pytest.mark.skipif(
    native.joint_trajectory is None, reason="no Arm C++ trajectory kernel"
)
def test_p7_duration_rounding_does_not_append_a_waypoint():
    for distance, speed, ramp in product((0.04, 0.5, 1.0), (0.1, 1, 2), (0.5, 1, 2)):
        t = math.sqrt(distance) / math.sqrt(ramp)
        expected = 2 * t if speed / ramp >= t else distance / speed + speed / ramp
        path = native.joint_trajectory.independent(
            [0], [distance], [speed], [ramp], 0.01
        )
        assert len(path) == math.ceil(expected / 0.01)
        assert path[len(path) - 1] == [distance]


@pytest.mark.skipif(
    not hasattr(native.kinematics, "inverse_pose"), reason="no native IK retry"
)
@pytest.mark.parametrize(
    "model, goal, seed",
    [
        (
            "a7",
            [
                -1.088188,
                1.918875,
                -0.799909,
                -0.180321,
                -2.045439,
                -0.229824,
                -1.397357,
            ],
            [-1.242613, 1.694429, -0.502961, 0.011231, -2.106916, -0.362078, -1.57],
        ),
        (
            "a7_lite",
            [3.313283, -1.398914, -1.797599, -0.098643, -1.200479, -1.140711, 1.400288],
            [3.226323, -1.532919, -1.669314, 0.155515, -1.181145, -1.417499, 1.208383],
        ),
    ],
)
def test_near_singular_targets_do_not_require_scipy(monkeypatch, model, goal, seed):
    pytest.importorskip("pinocchio")
    from linkerbot_arm.arm.kinetix import ArmKinetix

    arm = ArmKinetix.from_builtin(model, "left")
    # Both examples previously needed the last, SLSQP, solver.
    monkeypatch.setattr(arm, "_inverse_compat", lambda *_: pytest.fail("Python retry"))
    pose = arm.forward_kinematics(goal)
    solved = arm.inverse_kinematics(pose, seed, tolerance=1e-6)
    lo, hi = np.array(arm.get_joint_limits()).T
    assert np.all(solved >= lo) and np.all(solved <= hi)
    data = arm._model.createData()
    pos, rot = arm._forward_kinematics(solved, data=data)
    xyz, orientation = arm._forward_kinematics(goal, data=data)
    assert np.linalg.norm(pos - xyz) < 1e-6
    assert np.linalg.norm(rot - orientation) < 2e-6


@pytest.mark.skipif(native.kinematics is None, reason="no Arm C++ Eigen kernel")
def test_h75_native_ik_can_continue_with_a_joint_at_its_limit():
    pin = pytest.importorskip("pinocchio")
    from linkerbot_arm.arm.kinetix import ArmKinetix

    arm = ArmKinetix.from_builtin(
        "h75", "right", tcp_offset=[0.01, -0.02, 0.03], world_frame="maestro"
    )
    goal = [
        2.79,
        0.22447474258229191,
        -0.5186127859874956,
        -0.05523119465581017,
        -0.8084092859108327,
        0.5971916166900566,
        -0.4369448737574946,
    ]
    seed = [
        2.7812842402876785,
        0.1461895428785978,
        -0.480371590343706,
        0.01623860147419799,
        -0.7637958639529403,
        0.6570780947550634,
        -0.4938713954022779,
    ]
    limits = arm.get_joint_limits()
    assert goal[0] == limits[0][1]
    data = arm._model.createData()
    pose = arm.forward_kinematics(goal, data=data)
    solved = arm._native_kinematics.inverse_pose(pose.to_list(), seed, limits, 1e-6)
    assert solved is not None
    assert all(lo <= q <= hi for q, (lo, hi) in zip(solved, limits, strict=True))
    p, rot = arm._forward_kinematics(solved, data=data)
    target_p, target_rot = arm._forward_kinematics(goal, data=data)
    assert np.linalg.norm(p - target_p) <= 1e-6
    assert np.linalg.norm(pin.log3(target_rot @ rot.T)) <= 1e-6


@pytest.mark.skipif(
    not hasattr(native.cartesian_line, "sample_joints"), reason="no native MoveL batch"
)
def test_batch_ik_cancel_reentrant_cursor_and_fallback():
    chain = native.kinematics([[0, 0, 0, 0, 0, 1]], [0] * 3, np.eye(3).ravel())
    seed, limits = [0.0], [(-1.0, 1.0)]
    line = native.cartesian_line([0] * 6, [0] * 5 + [0.3], 1, 1, 1, 1, 0.01)
    expected = line.sample_joints(chain, seed, limits)
    assert len(expected) > 8 and expected[-1][0] == pytest.approx(0.3, abs=1e-4)
    calls = 0

    def cancel():
        nonlocal calls
        calls += 1
        return calls == 2

    assert line.sample_joints(chain, seed, limits, cancelled=cancel) == []

    def reenter():
        line.next()
        return False

    assert line.sample_joints(chain, seed, limits, cancelled=reenter) == expected
    unreachable = native.cartesian_line([0] * 6, [0.1] + [0] * 5, 1, 1, 1, 1, 1)
    with pytest.raises(RuntimeError, match="IK failed"):
        unreachable.sample_joints(chain, seed, limits, fallback=lambda *_: [])
    with pytest.raises(RuntimeError, match="tolerance"):
        unreachable.sample_joints(chain, seed, limits, fallback=lambda *_: [0.0])


@pytest.mark.skipif(native.linear_plan is None, reason="no native retiming")
@pytest.mark.parametrize("model", ["a7_lite", "h75"])
def test_bounded_line_uses_native_batch_and_preserves_overrides(model, monkeypatch):
    pytest.importorskip("pinocchio")
    from types import SimpleNamespace

    from linkerbot_arm.arm.common import _linear_trajectory as planner
    from linkerbot_arm.arm.kinetix import ArmKinetix
    from linkerbot_arm.motion_timer import MotionTimer

    kx = ArmKinetix.from_builtin(model, "right")
    arm = SimpleNamespace(_kx=kx, _motors=range(7), _motion_timer=MotionTimer())
    seed = np.mean(kx.get_joint_limits(), axis=1)
    current = kx.forward_kinematics(seed.tolist())
    target = kx.forward_kinematics((seed + [0.02, -0.01, 0, 0, 0.01, 0, 0]).tolist())

    def plan():
        return planner.plan_bounded_linear(
            arm,
            current,
            seed.tolist(),
            target,
            profiles=([0.03] * 7, None, None),
            max_velocity=0.05,
            acceleration=0.4,
            max_angular_velocity=0.4,
            angular_acceleration=2.0,
        )

    with monkeypatch.context() as patch:
        patch.setattr(
            planner, "plan_linear", lambda *_a, **_kw: pytest.fail("Python retry")
        )
        patch.setattr(
            arm._motion_timer,
            "_wait_cancelled",
            lambda *_: pytest.fail("Python polling"),
        )
        points, result = plan()
        arm._motion_timer.cancel()
        assert plan() == ([], None)
        arm._motion_timer.start(0)
    assert result["time_scale"] > 1
    if native.linear_samples:
        assert isinstance(points, native.linear_samples)
        assert len(points) == result["waypoints"]
        assert points[-1] == points[len(points) - 1]
    assert max(result["peak_joint_velocity"]) <= 0.03000001
    orig = kx.plan_move_l
    calls = []

    def custom(*args, **kwargs):
        calls.append(True)
        return orig(*args, **kwargs)

    monkeypatch.setattr(kx, "plan_move_l", custom)
    other, summary = plan()
    assert len(calls) > 1 and summary == result
    np.testing.assert_allclose(points, other, rtol=0, atol=1e-12)
