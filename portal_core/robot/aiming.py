"""Point the PTZ payload at what the waypoint meant, from where the robot actually stands. Pure.

A waypoint configures a heading and a PTZ pan, and the robot reaches that heading only to within the gait's yaw
tolerance. Over nine recorded runs the yaw error was between +12.4 and +26.8 degrees, so no fixed offset removes it.
At 2x zoom the horizontal field of view is 34.5 degrees (half: 17.2). Uncorrected, the cart lay 17.6 and 23.3 degrees
off the camera axis in the first two captures and both frames showed a blank wall.

The pan is therefore corrected at the moment of capture, by the heading error measured then.

The correction is bounded by the arrive tolerance ([USER 2026-12-18]). Beyond it the mission has already abandoned the
waypoint, so there is no pose worth aiming from.
"""
from __future__ import annotations


def _wrap_deg(angle: float) -> float:
    """Signed angle in (-180, 180]."""
    return (angle + 180.0) % 360.0 - 180.0


def compensated_pan(*, configured_pan_deg: float, commanded_yaw_deg: float, achieved_yaw_deg: float,
                    limit_deg: float) -> tuple[float, dict]:
    """The pan to command now, and what it was made of.

    `configured_pan_deg` is the waypoint's own pan: where the camera should point relative to the heading
    the robot was asked to hold. The correction added here is the heading it failed to hold by, so the
    camera ends up pointing where the waypoint meant regardless of how the robot came to rest.

    Returns the pan and a record of the correction, which goes into the capture so an image can be
    explained later: a frame that still missed should show whether the gimbal ran out of travel.
    """
    error = _wrap_deg(commanded_yaw_deg - achieved_yaw_deg)
    correction = max(-limit_deg, min(limit_deg, error))
    return configured_pan_deg + correction, {
        'configured_pan_deg': float(configured_pan_deg),
        'yaw_error_deg': float(error),
        'correction_deg': float(correction),
        'clamped': bool(abs(error) > limit_deg),
        'limit_deg': float(limit_deg),
    }
