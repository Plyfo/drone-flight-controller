"""
BONUS A - Stability calibration and stick feel.

Goal: when the drone is sitting still the sticks should produce exactly
zero motion, and when the pilot moves a stick the response should feel
smooth and predictable at every throttle setting and lean angle.

Read docs/BONUS_A_STABILITY_CALIBRATION.md before starting.
"""

import math  # noqa: F401  (you will need this)

from flight_controller.config import (
    DEADBAND_US,
    PWM_HALF_RANGE,
    PWM_MAX,
    PWM_MID,
    PWM_MIN,
)


def measure_center(samples: list[int]) -> int:
    """Average stick readings taken while nobody is touching the stick.

    Args:
        samples: Raw readings from one channel (at least one value).

    Returns:
        The mean of the samples, rounded to the nearest integer.

    Raises:
        ValueError: If ``samples`` is empty.

    Example:
        >>> measure_center([1503, 1505, 1504, 1506])
        1504
    """
    raise NotImplementedError("TODO: measure_center")


def compute_trim(measured_center_us: int, target_center_us: int = PWM_MID) -> int:
    """Trim needed so that the measured center becomes the true center.

    Example:
        >>> compute_trim(1504)
        -4
    """
    raise NotImplementedError("TODO: compute_trim")


def apply_trim(value_us: int, trim_us: int) -> int:
    """Add a trim offset to a raw channel value and clamp to 1000 ... 2000.

    Example:
        >>> apply_trim(1504, -4)
        1500
    """
    raise NotImplementedError("TODO: apply_trim")


def map_endpoints(value_us: int, raw_min_us: int, raw_max_us: int) -> int:
    """Stretch a channel whose physical travel does not reach 1000 / 2000.

    ExpressLRS on the T8L sends about 988 to 2012, and a worn or
    miscalibrated stick may only travel from e.g. 1020 to 1985. Map the
    measured range onto the full 1000 ... 2000 range using the two-point
    linear map (Equation Sheet, Section 2). Round to the nearest integer
    and clamp.

    Example:
        >>> map_endpoints(1985, 1020, 1985)
        2000
    """
    raise NotImplementedError("TODO: map_endpoints")


def rescale_deadband(
    value_us: int,
    center_us: int = PWM_MID,
    deadband_us: int = DEADBAND_US,
) -> float:
    """A smoother deadband that returns a normalized stick (-1 ... +1).

    The simple deadband in Part 1 causes a small "jump" at the edge of the
    dead zone (output goes from 0 straight to 21/500). This version starts
    at zero at the edge of the dead zone and still reaches +/-1.0 at full
    stick:

        d = value_us - center_us
        if |d| <= deadband:  result = 0.0
        else:                result = sign(d) * (|d| - deadband) / (500 - deadband)

    Clamp the result to -1.0 ... +1.0.

    Example:
        >>> rescale_deadband(2000)
        1.0
        >>> rescale_deadband(1520)
        0.0
    """
    raise NotImplementedError("TODO: rescale_deadband")


def apply_expo(stick: float, expo: float) -> float:
    """Soften the stick near center while keeping full range at the ends.

        out = (1 - expo) * stick + expo * stick^3

    ``expo`` = 0.0 gives a straight line. ``expo`` = 0.3 is a common
    starting value. Raise ``ValueError`` if expo is outside 0.0 ... 1.0.

    Example:
        >>> apply_expo(1.0, 0.3)
        1.0
        >>> round(apply_expo(0.5, 0.3), 4)
        0.3875
    """
    raise NotImplementedError("TODO: apply_expo")


def hover_centered_throttle(throttle: float, hover: float) -> float:
    """Re-shape the throttle so that a CENTERED stick (0.5) means hover.

    Two straight lines that meet at (0.5, hover):
        0.0 ... 0.5  maps to  0.0 ... hover
        0.5 ... 1.0  maps to  hover ... 1.0

    Args:
        throttle: Normalized throttle stick 0.0 ... 1.0.
        hover: Hover throttle from ``physics.hover_throttle``.

    Example:
        >>> hover_centered_throttle(0.5, 0.42)
        0.42
    """
    raise NotImplementedError("TODO: hover_centered_throttle")


def tilt_compensated_throttle(
    throttle: float,
    roll_deg: float,
    pitch_deg: float,
) -> float:
    """Boost throttle when leaning so the drone does not lose altitude.

    Only the vertical part of the thrust holds the drone up
    (Equation Sheet, Section 6), so divide by cos(roll) * cos(pitch).
    Clamp the result to 0.0 ... 1.0.

    Example:
        >>> round(tilt_compensated_throttle(0.42, 30.0, 0.0), 4)
        0.485
    """
    raise NotImplementedError("TODO: tilt_compensated_throttle")
