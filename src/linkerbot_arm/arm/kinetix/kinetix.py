import math
from collections.abc import Generator
from pathlib import Path
from typing import Literal

import numpy as np
import numpy.typing as npt
import pinocchio as pin
from pydantic import BaseModel

from linkerbot_arm.arm.common import Pose, WayPoint
from linkerbot_arm.arm.common import _native_planning as native
from linkerbot_arm.exceptions import ValidationError


class IKResult(BaseModel):
    """Result of an inverse kinematics solve attempt.

    Attributes:
        joint_angles: Solved joint angles (rad).  Empty when IK fails.
        error: ``None`` on success; human-readable error string on failure.
    """

    joint_angles: list[float]
    error: str | None = None

    def is_ok(self) -> bool:
        """Return ``True`` when the solve succeeded."""
        return self.error is None


def _native_chain(arm):
    """Reuse Pinocchio's URDF, fixed joints, world transform and TCP calibration."""
    model = arm._model
    if model.nq != 7 or model.nv != 7:
        return None
    # Non-serial and multi-DOF custom models keep Pinocchio's general algorithms.
    if model.njoints != 8 or any(
        model.parents[i] != i - 1 or model.joints[i].nv != 1 for i in range(1, 8)
    ):
        return None
    zero = np.zeros(model.nq)
    axes = pin.computeFrameJacobian(
        model, arm._fk_data, zero, arm._ee_frame_id, pin.ReferenceFrame.WORLD
    )
    if not np.allclose(np.linalg.norm(axes[3:], axis=0), 1.0, atol=1e-10, rtol=0):
        return None
    position, rotation = arm._forward_kinematics(zero, data=arm._fk_data)
    return native.kinematics(
        axes.T.tolist(), position.tolist(), rotation.ravel().tolist()
    )


class ArmKinetix:
    """FK / IK solver and Cartesian motion planner for a robot arm.

    The kinematic chain is loaded from a user-supplied URDF file.  An
    optional TCP (Tool Centre Point) offset extends the chain beyond the
    last URDF link.  For arms whose URDFs ship with this package, see
    :meth:`from_builtin` for a convenience factory.

    Two world-frame conventions are supported:

    * ``"urdf"``    – native URDF frame (default).
    * ``"maestro"`` – 90° Z-rotation with the origin shifted to joint 2,
      matching the Maestro system.

    Args:
        urdf_path: Path to the URDF file describing the kinematic chain.
        tcp_offset: ``[x, y, z]`` translation (m) from the last URDF link
            to the actual tool centre point.
        world_frame: Coordinate-frame convention.
        side: Optional ``"left"`` / ``"right"`` tag identifying which arm
            this instance represents.  Set automatically by
            :meth:`from_builtin`; ``None`` when the side is unknown.
    """

    def __init__(
        self,
        urdf_path: str | Path,
        *,
        tcp_offset: list[float] = [0.0, 0.0, 0.0],
        world_frame: Literal["urdf", "maestro"] = "urdf",
        side: Literal["left", "right"] | None = None,
    ) -> None:
        self._urdf_path = Path(urdf_path)
        if not self._urdf_path.is_file():
            raise FileNotFoundError(f"URDF file not found: {self._urdf_path}")
        self._side: Literal["left", "right"] | None = side
        self._model = self._load_model()

        self._world_frame = world_frame
        self._tcp_offset = tcp_offset
        self._perform_world_transform()
        self._ee_frame_id = self._build_ee_frame_id()
        self._fk_data = self._model.createData()
        self._native_kinematics = _native_chain(self)
        self._builtin = False

        self._joint_limits = list(
            zip(self._model.lowerPositionLimit, self._model.upperPositionLimit)
        )
        native.validate_joint_bounds(self._joint_limits, self._model.nq)

    def set_joint_limits(self, limits: list[tuple[float, float]]) -> None:
        if len(limits) != self._model.nq:
            raise ValueError(f"Expected {self._model.nq} limits, got {len(limits)}")
        try:
            validated = [(lower, upper) for lower, upper in limits]
            native.validate_joint_bounds(validated, self._model.nq)
        except (TypeError, OverflowError) as error:
            raise ValueError("Joint limits must be real numeric bounds") from error
        self._joint_limits = validated

    def get_joint_limits(self) -> list[tuple[float, float]]:
        return self._joint_limits.copy()

    @property
    def side(self) -> Literal["left", "right"] | None:
        """Side tag this instance was constructed with, or ``None``."""
        return self._side

    def _load_model(self) -> pin.Model:  # pyright: ignore[reportAttributeAccessIssue]
        """
        Load the Pinocchio model from the URDF.
        """
        return pin.buildModelFromUrdf(str(self._urdf_path))  # pyright: ignore[reportAttributeAccessIssue]

    @classmethod
    def from_builtin(
        cls,
        arm_type: Literal["a7_lite", "a7", "p7", "h75", "h75_pro"],
        side: Literal["left", "right"],
        *,
        tcp_offset: list[float] = [0.0, 0.0, 0.0],
        world_frame: Literal["urdf", "maestro"] = "urdf",
    ) -> "ArmKinetix":
        """Construct an ArmKinetix from a URDF bundled with this package.

        Convenience factory for arms whose URDFs ship inside
        ``linkerbot_arm.arm.kinetix.urdf``.  For arbitrary URDFs, use the
        regular constructor with a file path instead.

        Args:
            arm_type: Built-in arm identifier.
            side: ``"left"`` or ``"right"`` arm.
            tcp_offset: ``[x, y, z]`` translation (m) from the last URDF
                link to the actual tool centre point.
            world_frame: Coordinate-frame convention.
        """
        from importlib.resources import files

        from linkerbot_arm._transport import protocol

        try:
            resource = protocol.checked(protocol.native.layout, arm_type)["urdf"]
        except ValidationError as error:
            raise FileNotFoundError(
                f"URDF file not found: {arm_type}__{side}.urdf"
            ) from error
        path = files("linkerbot_arm.arm.kinetix.urdf") / f"{resource}__{side}.urdf"
        solver = cls(
            urdf_path=str(path),
            tcp_offset=tcp_offset,
            world_frame=world_frame,
            side=side,
        )
        solver._builtin = True
        return solver

    def _build_ee_frame_id(self):
        """Create and register a TCP frame in the Pinocchio model.

        The frame is placed at the last URDF link, translated by
        ``tcp_offset``.  The returned frame ID is used by FK and IK to
        query the end-effector pose and Jacobian.

        Returns:
            Pinocchio frame ID (int) of the newly added TCP frame.
        """
        last_frame = self._model.frames[self._model.nframes - 1]
        ee_placement = last_frame.placement * self._tcp_placement
        ee_frame = pin.Frame(  # pyright: ignore[reportAttributeAccessIssue]
            "tcp",
            last_frame.parentJoint,
            self._model.nframes - 1,
            ee_placement,
            pin.FrameType.OP_FRAME,  # pyright: ignore[reportAttributeAccessIssue]
        )
        return self._model.addFrame(ee_frame)

    def _perform_world_transform(self) -> None:
        """Bake a world-frame transformation into the first joint placement.

        For the ``"maestro"`` convention the model is rotated 90° about Z
        and the origin is shifted to joint 2, so that all subsequent FK/IK
        results are expressed in the Maestro coordinate system.
        """
        origin = None
        if self._world_frame == "maestro":
            oM2 = self._model.jointPlacements[1] * self._model.jointPlacements[2]
            origin = oM2.translation
        xyz, rotation, tcp, tool_rotation = native.calibration_frames(
            self._tcp_offset, origin
        )
        world_transform = pin.SE3(np.asarray(rotation).reshape(3, 3), np.asarray(xyz))
        self._tcp_placement = pin.SE3(
            np.asarray(tool_rotation).reshape(3, 3), np.asarray(tcp)
        )
        self._model.jointPlacements[1] = (
            world_transform * self._model.jointPlacements[1]
        )

    def _forward_kinematics(self, angles: npt.NDArray[np.float64], data=None):
        """Low-level FK returning raw NumPy arrays.

        Args:
            angles: Joint angles (rad), shape ``(nq,)``.
            data: Pinocchio ``Data`` for thread-safe reuse.  Falls back to
                the shared ``_fk_data`` instance when ``None``.

        Returns:
            ``(pos, rot)`` – 3-D position (m) and 3×3 rotation matrix of
            the TCP, both in the configured world frame.
        """
        kernel = getattr(self, "_native_kinematics", None)
        if kernel is not None and data is None:
            position, rotation = kernel.forward(np.asarray(angles).ravel().tolist())
            return np.asarray(position), np.asarray(rotation).reshape(3, 3)
        q = np.array(angles)
        data = self._fk_data if data is None else data
        pin.forwardKinematics(self._model, data, q)  # pyright: ignore[reportAttributeAccessIssue]
        pin.updateFramePlacements(self._model, data)  # pyright: ignore[reportAttributeAccessIssue]
        transform = data.oMf[self._ee_frame_id]
        pos: npt.NDArray[np.float64] = transform.translation.copy()
        rot: npt.NDArray[np.float64] = transform.rotation.copy()

        return pos, rot

    def forward_kinematics(self, angles: list[float], data=None) -> Pose:
        """Compute the TCP pose from joint angles.

        Args:
            angles: Joint angles (rad).
            data: Optional Pinocchio ``Data`` for thread-safe use.

        Returns:
            :class:`Pose` with ``(x, y, z)`` in metres and ``(rx, ry, rz)``
            as extrinsic ZYX Euler angles (rad).
        """
        kernel = getattr(self, "_native_kinematics", None)
        if data is None and kernel is not None:
            return Pose.from_list(
                kernel.forward_pose(np.asarray(angles).ravel().tolist())
            )
        from scipy.spatial.transform import Rotation

        pos, rot = self._forward_kinematics(np.array(angles), data)
        rotation = Rotation.from_matrix(rot)
        rz, ry, rx = rotation.as_euler("zyx", degrees=False)
        return Pose(
            x=pos[0],
            y=pos[1],
            z=pos[2],
            rx=rx,
            ry=ry,
            rz=rz,
        )

    def inverse_kinematics_result(
        self, pose: Pose, current_angles: list[float], *, tolerance: float = 1e-4
    ) -> IKResult:
        """Solve IK and wrap the outcome in an :class:`IKResult`.

        Solver non-convergence is reported in ``IKResult.error``. Invalid
        inputs (for example, a wrong joint count or an out-of-range tolerance)
        still raise the same exceptions as :meth:`inverse_kinematics`.

        Args:
            pose: Desired TCP pose.
            current_angles: Joint angles (rad) used as the initial guess.
            tolerance: Optional residual tolerance in m and rad, (0, 1e-4].

        Returns:
            :class:`IKResult` with solved angles on success, or an error
            message on failure.
        """
        try:
            options = {} if tolerance == 1e-4 else {"tolerance": tolerance}
            joint_angles = self.inverse_kinematics(
                pose, current_angles=current_angles, **options
            )
            return IKResult(joint_angles=joint_angles)
        except RuntimeError as e:
            return IKResult(joint_angles=[], error=str(e))

    def inverse_kinematics(
        self, pose: Pose, current_angles: list[float], *, tolerance: float = 1e-4
    ) -> list[float]:
        """Solve inverse kinematics for a desired TCP pose.

        The native seven-axis solver uses bounded damped least squares,
        projected dogleg and bounded retries. For custom chains the
        compatible solvers are:

        1. **DLS** – Damped Least-Squares with null-space joint-limit
           avoidance (iterative, fastest when near the target).
        2. **dogbox** – ``scipy.optimize.least_squares`` with box
           constraints and analytic Jacobian.
        3. **SLSQP** – ``scipy.optimize.minimize`` with analytic gradient
           (most robust fallback).

        The 6-D residual combines position error and orientation error
        (SO(3) log map).  The orientation component is scaled by
        ``ORIENT_WEIGHT`` so that position accuracy is prioritised.

        Args:
            pose: Target TCP pose (position in m, orientation as extrinsic
                ZYX Euler angles in rad).
            current_angles: Joint angles (rad) used as the initial guess.
            tolerance: Residual tolerance in m and rad, (0, 1e-4].

        Returns:
            Solved joint angles (rad).

        Raises:
            RuntimeError: If all three solvers fail to converge.
        """
        if (
            isinstance(tolerance, bool)
            or not isinstance(tolerance, (int, float))
            or not math.isfinite(tolerance)
            or not 0 < tolerance <= 1e-4
        ):
            raise ValidationError("tolerance must be finite and in (0, 1e-4]")
        kernel = getattr(self, "_native_kinematics", None)
        if kernel is not None:
            solved = kernel.inverse_pose(
                pose.to_list(), current_angles, self._joint_limits, tolerance
            )
            if solved is not None:
                return solved
            if self._builtin:
                raise RuntimeError("Inverse kinematics failed to converge")
        return self._inverse_compat(pose, current_angles, tolerance)

    def _inverse_compat(
        self, pose: Pose, current_angles: list[float], tolerance: float
    ) -> list[float]:
        """Support custom models and the SciPy last resort."""
        from scipy.optimize import least_squares, minimize
        from scipy.spatial.transform import Rotation

        target_pos: npt.NDArray[np.float64] = np.array([pose.x, pose.y, pose.z])
        target_R = Rotation.from_euler(
            "zyx", [pose.rz, pose.ry, pose.rx], degrees=False
        ).as_matrix()
        kernel = getattr(self, "_native_kinematics", None)
        # The serial chain already has a calibrated TCP. Only general models
        # need per-solve Pinocchio data; keep log3's half-turn convention.
        data = self._model.createData() if kernel is None else None

        ORIENT_WEIGHT = 1.0  # down-weight orientation vs position

        def residual(q: npt.NDArray[np.float64]) -> npt.NDArray[np.float64]:
            pos, rot = self._forward_kinematics(q, data)
            R_err = target_R @ rot.T
            return np.concatenate([target_pos - pos, ORIENT_WEIGHT * pin.log3(R_err)])  # pyright: ignore[reportAttributeAccessIssue]

        def jac(q: npt.NDArray[np.float64]) -> npt.NDArray[np.float64]:
            if kernel is not None:
                # Native columns are TCP twists in LOCAL_WORLD_ALIGNED.
                J_full = np.asarray(kernel.jacobian(q.tolist())).T
            else:
                pin.computeJointJacobians(self._model, data, q)  # pyright: ignore[reportAttributeAccessIssue]
                pin.updateFramePlacements(self._model, data)  # pyright: ignore[reportAttributeAccessIssue]
                J_full = pin.getFrameJacobian(  # pyright: ignore[reportAttributeAccessIssue]
                    self._model,
                    data,
                    self._ee_frame_id,
                    pin.ReferenceFrame.LOCAL_WORLD_ALIGNED,  # pyright: ignore[reportAttributeAccessIssue]
                ).copy()
            J_full[3:, :] *= ORIENT_WEIGHT
            return -J_full

        def objective(q: npt.NDArray[np.float64]) -> float:
            r = residual(q)
            return 0.5 * float(r @ r)

        def gradient(q: npt.NDArray[np.float64]) -> npt.NDArray[np.float64]:
            r = residual(q)
            J = jac(q)
            return J.T @ r  # ∇(0.5‖r‖²) = Jᵀ r

        _ERR_TOL: float = tolerance
        _COST_TOL: float = 0.5 * _ERR_TOL**2
        _OPT_TOL: float = 1e-15

        q0 = np.array(current_angles)
        lo = np.array([limit[0] for limit in self._joint_limits])
        hi = np.array([limit[1] for limit in self._joint_limits])

        # --- 1. DLS (Damped Least-Squares) ---
        if kernel is None:
            try:
                q_dls = self._solve_dls(
                    data,
                    target_pos,
                    target_R,
                    q0,
                    lo,
                    hi,
                    orient_weight=ORIENT_WEIGHT,
                    err_tol=_ERR_TOL,
                )
                if q_dls is not None:
                    return q_dls.tolist()
            except Exception:
                pass  # fall through to dogbox

        # --- 2. dogbox (least_squares) ---
        try:
            res_dogbox = least_squares(
                residual,
                q0,
                jac=jac,  # pyright: ignore[reportArgumentType]
                bounds=(lo, hi),
                method="dogbox",
                ftol=_OPT_TOL,
                xtol=_OPT_TOL,
                gtol=_OPT_TOL,
                max_nfev=100,
            )
            cost_dogbox = 0.5 * float(res_dogbox.fun @ res_dogbox.fun)
            if cost_dogbox < _COST_TOL:
                return res_dogbox.x.tolist()
        except Exception:
            pass  # fall through to SLSQP

        # --- 3. SLSQP (minimize) ---
        bounds = list(zip(lo, hi))
        res_slsqp = minimize(
            objective,
            q0,
            method="SLSQP",
            jac=gradient,
            bounds=bounds,
            options={
                "ftol": _OPT_TOL,
                "eps": _OPT_TOL,
                "maxiter": 100,
                "disp": False,
            },
        )

        if res_slsqp.fun < _COST_TOL:
            return res_slsqp.x.tolist()
        raise RuntimeError("Inverse kinematics failed to converge")

    # ------------------------------------------------------------------
    # DLS (Damped Least-Squares) solver
    # ------------------------------------------------------------------

    def _solve_dls(
        self,
        data: object,
        target_pos: npt.NDArray[np.float64],
        target_R: npt.NDArray[np.float64],
        q0: npt.NDArray[np.float64],
        lo: npt.NDArray[np.float64],
        hi: npt.NDArray[np.float64],
        *,
        orient_weight: float = 1.0,
        max_iter: int = 100,
        err_tol: float = 1e-4,
        damp: float = 1e-6,
        null_space_gain: float = 0.5,
    ) -> npt.NDArray[np.float64] | None:
        """Damped Least-Squares IK with null-space joint-limit avoidance.

        Returns the solved joint angles, or ``None`` when convergence
        was not reached within *max_iter* iterations.
        """
        q = np.clip(q0.copy(), lo, hi)

        for _ in range(max_iter):
            pin.computeJointJacobians(self._model, data, q)  # pyright: ignore[reportAttributeAccessIssue]
            pin.updateFramePlacements(self._model, data)  # pyright: ignore[reportAttributeAccessIssue]

            pos, rot = self._forward_kinematics(q, data)

            err_pos = target_pos - pos
            R_err = target_R @ rot.T
            err_orient: npt.NDArray[np.float64] = pin.log3(R_err)  # pyright: ignore[reportAttributeAccessIssue]

            if (
                np.linalg.norm(err_pos) < err_tol
                and np.linalg.norm(err_orient) < err_tol
            ):
                return q

            J: npt.NDArray[np.float64] = pin.getFrameJacobian(  # pyright: ignore[reportAttributeAccessIssue]
                self._model,
                data,
                self._ee_frame_id,
                pin.ReferenceFrame.LOCAL_WORLD_ALIGNED,  # pyright: ignore[reportAttributeAccessIssue]
            )

            J_w = J.copy()
            J_w[3:, :] *= orient_weight
            err = np.concatenate([err_pos, orient_weight * err_orient])

            JJT = J_w @ J_w.T
            J_pinv = J_w.T @ np.linalg.inv(JJT + damp * np.eye(6))
            dq = J_pinv @ err

            # Null-space joint-limit avoidance
            null_space = np.eye(self._model.nv) - J_pinv @ J_w
            limit_grad = _compute_joint_limit_gradient(q, lo, hi)
            dq += null_space_gain * (null_space @ limit_grad)

            q = pin.integrate(self._model, q, dq)  # pyright: ignore[reportAttributeAccessIssue]
            q = np.clip(q, lo, hi)

        return None  # did not converge

    @staticmethod
    def _trap_params(
        dist: float, v_max: float, a_max: float
    ) -> tuple[float, float, float, float]:
        """Compute symmetric trapezoidal velocity-profile parameters.

        If *dist* is too short to reach *v_max*, a triangular profile
        (zero cruise phase) is used instead.

        Args:
            dist: Total distance (m or rad).
            v_max: Maximum velocity.
            a_max: Maximum acceleration.

        Returns:
            ``(t_acc, v_peak, t_cruise, T)``:
            acceleration time, peak velocity reached, cruise time, and
            total motion time.
        """
        try:
            return tuple(native.trapezoid_params(dist, v_max, a_max))
        except ValueError as error:
            raise ValidationError(str(error)) from error

    @staticmethod
    def _trap_s(
        t: float,
        t_acc: float,
        v_peak: float,
        t_cruise: float,
        a: float,
        dist: float,
    ) -> float:
        """Evaluate normalised progress along a trapezoidal profile.

        Returns a value *s* ∈ [0, 1] representing the fraction of *dist*
        covered at elapsed time *t*.  The three phases (acceleration,
        cruise, deceleration) are evaluated piece-wise.
        """
        return native.trapezoid_progress(t, t_acc, v_peak, t_cruise, a, dist)

    def _make_line(
        self,
        current_pose: Pose,
        target_pose: Pose,
        max_velocity: float,
        acceleration: float,
        max_angular_velocity: float,
        angular_acceleration: float,
        *,
        waypoint_interval: float,
        ik_tolerance: float = 1e-4,
    ):
        """Validate a lazy or batch MoveL request using the same contract."""
        for name, value in (
            ("waypoint_interval", waypoint_interval),
            ("max_velocity", max_velocity),
            ("acceleration", acceleration),
            ("max_angular_velocity", max_angular_velocity),
            ("angular_acceleration", angular_acceleration),
            ("ik_tolerance", ik_tolerance),
        ):
            try:
                valid = (
                    not isinstance(value, bool) and math.isfinite(value) and value > 0
                )
            except (TypeError, ValueError, OverflowError) as error:
                raise ValidationError(f"{name} must be finite and positive") from error
            if not valid:
                raise ValidationError(f"{name} must be finite and positive")
        if ik_tolerance > 1e-4:
            raise ValidationError("ik_tolerance must not exceed 1e-4")
        for name, pose in (
            ("current_pose", current_pose),
            ("target_pose", target_pose),
        ):
            try:
                valid = all(math.isfinite(value) for value in pose.to_list())
            except (TypeError, ValueError, OverflowError) as error:
                raise ValidationError(f"{name} components must be finite") from error
            if not valid:
                raise ValidationError(f"{name} components must be finite")

        try:
            return native.cartesian_line(
                current_pose.to_list(),
                target_pose.to_list(),
                max_velocity,
                acceleration,
                max_angular_velocity,
                angular_acceleration,
                waypoint_interval,
            )
        except ValueError as error:
            raise ValidationError(str(error)) from error

    def _can_batch_line(self) -> bool:
        return (
            getattr(self.plan_move_l, "__func__", None) is ArmKinetix.plan_move_l
            and self._uses_builtin_ik()
            and getattr(self, "_native_kinematics", None) is not None
        )

    def _uses_builtin_ik(self) -> bool:
        return (
            getattr(self.inverse_kinematics_result, "__func__", None)
            is ArmKinetix.inverse_kinematics_result
            and getattr(self.inverse_kinematics, "__func__", None)
            is ArmKinetix.inverse_kinematics
        )

    def _line_fallback(self, sample, seed, tolerance):
        pose = Pose.from_list(sample)
        try:
            return self._inverse_compat(pose, seed, tolerance)
        except RuntimeError as error:
            raise RuntimeError(
                f"plan_move_l: IK failed to converge (pose={pose})"
            ) from error

    def plan_move_l(
        self,
        current_pose: Pose,
        current_angles: list[float],
        target_pose: Pose,
        max_velocity: float,
        acceleration: float,
        max_angular_velocity: float,
        angular_acceleration: float,
        *,
        waypoint_interval: float = 0.01,
        ik_tolerance: float = 1e-4,
    ) -> Generator[WayPoint, None, None]:
        """Plan a Cartesian straight-line (MoveL) trajectory.

        Generates waypoints along a linear Cartesian path from
        *current_pose* to *target_pose*.  Translation and rotation each
        follow their own trapezoidal velocity profile (independent
        velocity / acceleration limits); total motion time equals the
        slower of the two.

        Orientation is interpolated via Slerp (shortest-path rotation).
        Each intermediate pose is converted to joint space through IK,
        seeded with the previous solution for fast convergence and
        smooth joint-space motion between consecutive waypoints.
        Motion parameters must be finite and positive even for zero displacement.

        Args:
            current_pose: Starting TCP pose.
            current_angles: Starting joint angles (rad), IK seed for the
                first waypoint.
            target_pose: Desired final TCP pose.
            max_velocity: Maximum linear velocity (m/s).
            acceleration: Linear acceleration (m/s²).
            max_angular_velocity: Maximum angular velocity (rad/s).
            angular_acceleration: Angular acceleration (rad/s²).
            waypoint_interval: Time step between waypoints (s, default 10 ms).
            ik_tolerance: IK residual tolerance in m and rad. Smaller values
                avoid repeated angles when low-speed samples are close together.

        Yields:
            :class:`WayPoint` with ``pose``, ``duration``, and ``angles``
            for each time step, ending exactly at *target_pose*.

        Raises:
            ValidationError: If poses or motion parameters are invalid.
            RuntimeError: If IK fails for any intermediate waypoint.
        """
        line = self._make_line(
            current_pose,
            target_pose,
            max_velocity,
            acceleration,
            max_angular_velocity,
            angular_acceleration,
            waypoint_interval=waypoint_interval,
            ik_tolerance=ik_tolerance,
        )
        kernel = getattr(self, "_native_kinematics", None)
        seed = list(current_angles)
        if line.duration == 0:
            if kernel is not None:
                try:
                    _, seed = line.next_joints(
                        kernel, seed, self._joint_limits, ik_tolerance
                    )
                except ValueError as error:
                    raise ValidationError(str(error)) from error
            yield WayPoint(pose=target_pose, duration=0.0, angles=seed)
            return

        # Preserve custom IK hooks. Standard chains obtain the next pose
        # and bounded joint solution together, without a Python round trip.
        if kernel is not None and self._uses_builtin_ik():
            while (
                point := line.next_joints(
                    kernel, seed, self._joint_limits, ik_tolerance
                )
            ) is not None:
                sample, solved = point
                pose = Pose.from_list(sample)
                if not solved:
                    if self._builtin:
                        raise RuntimeError(
                            f"plan_move_l: IK failed to converge (pose={pose})"
                        )
                    solved = self._line_fallback(sample, seed, ik_tolerance)
                seed = solved
                yield WayPoint(pose=pose, duration=waypoint_interval, angles=seed)
            return

        samples = iter(line.next, None)
        if kernel is None and (
            self._trap_params is not ArmKinetix._trap_params
            or self._trap_s is not ArmKinetix._trap_s
        ):
            # Custom profile callbacks determine time/progress only. Check
            # their full sequence before invoking the first user IK callback.
            distance, angle = native.line_extent(
                current_pose.to_list(), target_pose.to_list()
            )
            pos = self._trap_params(distance, max_velocity, acceleration)
            rot = self._trap_params(angle, max_angular_velocity, angular_acceleration)
            if not (math.isfinite(pos[3]) and math.isfinite(rot[3])):
                raise ValidationError("Cartesian motion duration must be finite")
            custom = []
            t = 0.0
            while True:
                next_t = t + waypoint_interval
                if next_t <= t:
                    raise ValidationError(
                        "waypoint_interval is too small to advance planning time"
                    )
                t = next_t
                if t >= max(pos[3], rot[3]):
                    break
                custom.append(
                    line.interpolate(
                        self._trap_s(t, *pos[:3], acceleration, distance),
                        self._trap_s(t, *rot[:3], angular_acceleration, angle),
                    )
                )
            custom.append(target_pose.to_list())
            samples = iter(custom)

        for sample in samples:
            pose = Pose.from_list(sample)
            if kernel is None:
                options = {} if ik_tolerance == 1e-4 else {"tolerance": ik_tolerance}
                ik = self.inverse_kinematics_result(
                    pose, current_angles=seed, **options
                )
            else:
                ik = self.inverse_kinematics_result(pose, seed, tolerance=ik_tolerance)
            if not ik.is_ok():
                raise RuntimeError(f"plan_move_l: IK failed to converge (pose={pose})")
            seed = ik.joint_angles
            yield WayPoint(pose=pose, duration=waypoint_interval, angles=seed)


# ─── Module-level helpers ─────────────────────────────────────────


def _compute_joint_limit_gradient(
    q: npt.NDArray[np.float64],
    lower: npt.NDArray[np.float64],
    upper: npt.NDArray[np.float64],
    margin: float = 0.05,
) -> npt.NDArray[np.float64]:
    """Compute a gradient that pushes joints away from their limits.

    When a joint is within *margin* (fraction of its range) of a bound,
    a repulsive term is generated.  Used by DLS null-space projection.
    """
    grad = np.zeros_like(q)
    for i in range(len(q)):
        q_range = upper[i] - lower[i]
        if q_range <= 0:
            continue
        margin_abs = margin * q_range
        dist_to_lower = q[i] - lower[i]
        dist_to_upper = upper[i] - q[i]
        if dist_to_lower < margin_abs:
            grad[i] += (margin_abs - dist_to_lower) / margin_abs
        if dist_to_upper < margin_abs:
            grad[i] -= (margin_abs - dist_to_upper) / margin_abs
    return grad
