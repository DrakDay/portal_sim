"""Point the PTZ payload at what the waypoint meant, from where the robot actually stands. Pure.

Why this exists (2026-12-18). A waypoint configures a heading and a PTZ pan; the robot reaches that
heading only to within the gait's yaw tolerance. Measured over nine recorded runs the yaw error was
+12.4, +12.7, +13.0, +14.0, +19.7, +19.8, +19.9, +20.2 and +26.8 degrees -- it is not a fixed offset
that could be configured away, and the user said as much when the first fix was proposed.

At 2x zoom the payload's horizontal field of view is 34.5 degrees, so half of it is 17.2. Both captures
of the first working R4 run therefore missed: the cart lay 17.6 and 23.3 degrees off the camera axis and
the frames came back as a blank wall. Widening the lens enough to absorb the tolerance would mean giving
up the zoom (hfov 69 at 1x), and would still only cover errors seen so far rather than the 20 degrees
the tolerance actually permits.

A gimbal is the right instrument for this. Its pan is chosen at the moment of capture, when the robot's
own heading is already known, so it does not have to predict the error -- it measures it and turns by
that much. On real hardware the same argument holds more strongly: a gimbal resolves fractions of a
degree where a legged gait lands tens of degrees out.

Compensation is bounded by the arrive tolerance (the user chose this on 2026-12-18): beyond it the
mission has already decided the robot is not standing where it should and the waypoint is abandoned, so
a gimbal straining past that point would be aiming from a pose the mission itself rejected.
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
