from linkerbot_arm._transport.protocol import native as _wire
from linkerbot_arm.arm.common import _native_planning as _planning

MIN_VELOCITY = 0.0
MAX_VELOCITY = 50.0
DEFAULT_VELOCITY = 0.5

MIN_ACCELERATION = 1.0
MAX_ACCELERATION = 50.0
DEFAULT_ACCELERATION = 10.0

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

# Older Transport wheels can still serve other models. Never infer a fallback
# table from the legacy scalars: A7 Lite requires the native J1..J7 codec.
MIT_AXIS_LIMITS = tuple(tuple(axis) for axis in getattr(_wire, "mit_axis_limits", ()))
# Preserve the legacy RS00 scalars for old importers, never for encoding.
(
    (MIT_P_MIN, MIT_P_MAX),
    (MIT_V_MIN, MIT_V_MAX),
    (MIT_KP_MIN, MIT_KP_MAX),
    (MIT_KD_MIN, MIT_KD_MAX),
    (MIT_T_MIN, MIT_T_MAX),
) = _wire.mit_limits
MIT_HOLD_KP, MIT_HOLD_KD = _wire.mit_hold_gains

# A7 Lite CSP (run_mode=5) velocity limit register 0x7017
CSP_LIMIT_SPD_MIN = 0.0
CSP_LIMIT_SPD_MAX = MIT_V_MAX
