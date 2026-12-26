from __future__ import annotations

from linkerbot_arm.arm.common import _native_planning as _planning

NUM_JOINTS = 7

MIN_VELOCITY = 0.0
MAX_VELOCITY = 50.0

MIN_ACCELERATION = 1.0
MAX_ACCELERATION = 50.0

(
    MOVE_L_MAX_MAX_VELOCITY,
    MOVE_L_MAX_MAX_ANGULAR_VELOCITY,
    MOVE_L_MAX_ACCELERATION,
    MOVE_L_MAX_ANGULAR_ACCELERATION,
) = _planning.line_maxima
(
    MOVE_L_DEFAULT_MAX_VELOCITY,
    MOVE_L_DEFAULT_MAX_ANGULAR_VELOCITY,
    MOVE_L_DEFAULT_ACCELERATION,
    MOVE_L_DEFAULT_ANGULAR_ACCELERATION,
) = _planning.line_defaults
