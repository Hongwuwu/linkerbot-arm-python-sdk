"""Arm C++ planners from the installed transport wheel."""

from linkerbot_transport import _native

joint_trajectory = _native.ArmJointTrajectory
limit_stream_target = _native.arm_limit_stream_target
trapezoid_duration = _native.arm_trapezoid_duration
joint_duration = _native.arm_joint_duration
trapezoid_params = _native.arm_trapezoid_params
trapezoid_progress = _native.arm_trapezoid_progress
kinematics = _native.ArmKinematics
calibration_frames = _native.arm_calibration_frames
validate_joint_bounds = _native.arm_validate_joint_bounds
cartesian_line = _native.ArmCartesianLine
linear_plan = _native.arm_plan_linear
linear_samples = _native.ArmLinearSamples
line_extent = _native.arm_line_extent
poses_close = _native.arm_poses_close
line_defaults = tuple(_native.arm_move_l_defaults)
line_maxima = tuple(_native.arm_move_l_maxima)
invalid_line_rate = _native.arm_invalid_move_l_rate
constrain_profiles = _native.arm_constrain_profiles
csp_start_matches = _native.arm_csp_start_matches
point_interval = _native.arm_point_interval
profile_change = _native.ArmProfileChange
write_motion_profile = _native.arm_write_motion_profile
valid_profile = _native.arm_valid_profile
validate_target = _native.arm_validate_target
arm_path = _native.ArmPath
