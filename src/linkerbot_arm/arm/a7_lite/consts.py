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

# A7 Lite extended-frame MIT / 运控 mode packing ranges (comm type 1)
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
