"""H75 IQ24 / IQ8 fixed-point helpers (big-endian on the wire)."""

from __future__ import annotations

import math

from linkerbot_arm._transport.protocol import native as _wire

_Scale = _wire.H75Scale
(
    DEFAULT_GEAR_RATIO,
    DEFAULT_RPM_FULL_SCALE,
    DEFAULT_CURRENT_FULL_SCALE_A,
    PROFILE_VELOCITY_SCALE,
) = _wire.h75_defaults


def float_to_iq24_be(value: float) -> bytes:
    """Encode a float as signed IQ24, big-endian (4 bytes)."""
    if not math.isfinite(value):
        # Preserve the legacy distinction between infinity and NaN.
        round(value)
    return _wire.saturated_iq24(value)


def iq24_be_to_float(data: bytes) -> float:
    """Decode big-endian IQ24 bytes to float."""
    if len(data) < 4:
        raise ValueError(f"IQ24 payload needs 4 bytes, got {len(data)}")
    return _wire.read_iq24(data[:4])


def iq8_be_to_float(data: bytes) -> float:
    """Decode H75 type-2 IQ8 payload (value = raw / 2^8)."""
    if not len(data):
        raise ValueError("IQ8 payload is empty")
    return _wire.read_iq8(data)


def rad_to_rev(rad: float) -> float:
    """Convert radians to revolutions (no gear). Prefer joint_* helpers for H75."""
    return _Scale.motor_turns(rad, 1.0)


def rev_to_rad(rev: float) -> float:
    """Convert revolutions to radians (no gear). Prefer joint_* helpers for H75."""
    return _Scale.radians(rev, 1.0)


def joint_rad_to_motor_rev(rad: float, gear_ratio: float) -> float:
    """Joint radians → motor-shaft revolutions (position ``0x0A``)."""
    if gear_ratio <= 0:
        raise ValueError(f"gear_ratio must be positive, got {gear_ratio}")
    return _Scale.motor_turns(rad, gear_ratio)


def motor_rev_to_joint_rad(rev: float, gear_ratio: float) -> float:
    """Motor-shaft revolutions → joint radians."""
    if gear_ratio <= 0:
        raise ValueError(f"gear_ratio must be positive, got {gear_ratio}")
    return _Scale.radians(rev, gear_ratio)


def rpm_to_rad_s(rpm: float) -> float:
    return _Scale.radians_s(rpm, 1.0)


def rad_s_to_rpm(rad_s: float) -> float:
    return _Scale.motor_rpm(rad_s, 1.0)


def joint_rad_s_to_motor_rpm(rad_s: float, gear_ratio: float) -> float:
    """Joint rad/s → motor-shaft RPM (for trapezoid ``0x1F`` before normalize)."""
    if gear_ratio <= 0:
        raise ValueError(f"gear_ratio must be positive, got {gear_ratio}")
    return _Scale.motor_rpm(rad_s, gear_ratio)


def motor_rpm_to_joint_rad_s(rpm: float, gear_ratio: float) -> float:
    """Motor-shaft RPM (e.g. measured ``0x05`` after ×full-scale) → joint rad/s."""
    if gear_ratio <= 0:
        raise ValueError(f"gear_ratio must be positive, got {gear_ratio}")
    return _Scale.radians_s(rpm, gear_ratio)


def joint_rad_s2_to_motor_rpm_s(rad_s2: float, gear_ratio: float) -> float:
    """Joint rad/s² → motor-shaft RPM/s (for trapezoid ``0x20``/``0x21``)."""
    if gear_ratio <= 0:
        raise ValueError(f"gear_ratio must be positive, got {gear_ratio}")
    return _Scale.motor_rpm(rad_s2, gear_ratio)


def motor_rpm_s_to_joint_rad_s2(rpm_s: float, gear_ratio: float) -> float:
    """Motor-shaft RPM/s → joint rad/s²."""
    if gear_ratio <= 0:
        raise ValueError(f"gear_ratio must be positive, got {gear_ratio}")
    return _Scale.radians_s(rpm_s, gear_ratio)


def joint_rad_s_to_profile_velocity_iq(
    rad_s: float,
    gear_ratio: float = DEFAULT_GEAR_RATIO,
    rpm_full_scale: float = DEFAULT_RPM_FULL_SCALE,
    *,
    profile_velocity_scale: float = PROFILE_VELOCITY_SCALE,
) -> float:
    """Joint rad/s → H75 ``0x1F`` IQ24 fraction in approximately [-1, 1].

    Per H75 protocol V1.02 appendix D: ``IQ = RPM / full_scale`` (example 6000 RPM).
    Trapezoid max speed uses **motor-shaft** RPM (same gear as position ``0x0A``):
    ``IQ = (ω_joint × scale × gear × 60 / 2π) / rpm_full_scale``.

    ``profile_velocity_scale`` (default :data:`PROFILE_VELOCITY_SCALE`) compensates
    for firmware cruise being slower than the datasheet mapping.
    """
    if rpm_full_scale <= 0:
        raise ValueError(f"rpm_full_scale must be positive, got {rpm_full_scale}")
    if profile_velocity_scale <= 0:
        raise ValueError(
            f"profile_velocity_scale must be positive, got {profile_velocity_scale}"
        )
    if gear_ratio <= 0:
        raise ValueError(f"gear_ratio must be positive, got {gear_ratio}")
    return _Scale.profile_fraction(
        rad_s, gear_ratio, rpm_full_scale, profile_velocity_scale
    )


def profile_velocity_iq_to_joint_rad_s(
    iq_frac: float,
    gear_ratio: float = DEFAULT_GEAR_RATIO,
    rpm_full_scale: float = DEFAULT_RPM_FULL_SCALE,
    *,
    profile_velocity_scale: float = PROFILE_VELOCITY_SCALE,
) -> float:
    """H75 ``0x1F`` IQ fraction → user-facing joint rad/s (undoes scale)."""
    if rpm_full_scale <= 0:
        raise ValueError(f"rpm_full_scale must be positive, got {rpm_full_scale}")
    if profile_velocity_scale <= 0:
        raise ValueError(
            f"profile_velocity_scale must be positive, got {profile_velocity_scale}"
        )
    if gear_ratio <= 0:
        raise ValueError(f"gear_ratio must be positive, got {gear_ratio}")
    return _Scale.profile_value(
        iq_frac, gear_ratio, rpm_full_scale, profile_velocity_scale
    )


def joint_rad_s2_to_profile_accel_iq(
    rad_s2: float,
    gear_ratio: float = DEFAULT_GEAR_RATIO,
    rpm_full_scale: float = DEFAULT_RPM_FULL_SCALE,
) -> float:
    """Joint rad/s² → H75 ``0x20``/``0x21`` IQ24 fraction in approximately [-1, 1].

    Vendor unit is motor-shaft **RPM/s**, normalized like velocity:
    ``IQ = (α_joint × gear × 60 / 2π) / rpm_full_scale``.
    """
    if rpm_full_scale <= 0:
        raise ValueError(f"rpm_full_scale must be positive, got {rpm_full_scale}")
    if gear_ratio <= 0:
        raise ValueError(f"gear_ratio must be positive, got {gear_ratio}")
    return _Scale.profile_fraction(rad_s2, gear_ratio, rpm_full_scale, 1.0)


def profile_accel_iq_to_joint_rad_s2(
    iq_frac: float,
    gear_ratio: float = DEFAULT_GEAR_RATIO,
    rpm_full_scale: float = DEFAULT_RPM_FULL_SCALE,
) -> float:
    """H75 ``0x20``/``0x21`` IQ fraction → joint rad/s²."""
    if rpm_full_scale <= 0:
        raise ValueError(f"rpm_full_scale must be positive, got {rpm_full_scale}")
    if gear_ratio <= 0:
        raise ValueError(f"gear_ratio must be positive, got {gear_ratio}")
    return _Scale.profile_value(iq_frac, gear_ratio, rpm_full_scale, 1.0)
