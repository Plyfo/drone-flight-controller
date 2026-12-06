"""
Part 2 - Flight physics.

These functions turn the Physics 1 equations in
docs/PHYSICS_EQUATION_SHEET.md into code. Each docstring names the
section of the sheet that you need.

Angles passed into and returned from these functions are in DEGREES.
Python's ``math.sin``, ``math.cos`` and ``math.tan`` expect RADIANS, so
convert with ``math.radians()`` / ``math.degrees()``.
"""

import math  # noqa: F401  (you will need this)

from flight_controller.config import (
    CAMERA_TILT_MAX_DEG,
    CAMERA_TILT_MIN_DEG,
    GRAVITY,
    MAX_TILT_DEG,
    MAX_YAW_RATE_DEG_S,
    MPH_TO_MPS,
)


def mph_to_mps(speed_mph: float) -> float:
    """Convert miles per hour to meters per second (Section 1).

    Example:
        >>> round(mph_to_mps(4.0), 3)
        1.788
    """
    raise NotImplementedError("TODO: mph_to_mps")


def weight_newtons(mass_kg: float, g: float = GRAVITY) -> float:
    """Return the weight of the drone, W = m * g (Section 5).

    Example:
        >>> round(weight_newtons(1.2), 3)
        11.772
    """
    raise NotImplementedError("TODO: weight_newtons")


def hover_throttle(
    mass_kg: float,
    max_total_thrust_n: float,
    g: float = GRAVITY,
) -> float:
    """Fraction of full throttle needed to hover (Section 5).

    To hover, total thrust must equal weight, so the required fraction is
    weight / maximum thrust.

    Args:
        mass_kg: Mass of the drone in kilograms.
        max_total_thrust_n: Thrust of all motors at full power, in newtons.
        g: Gravitational acceleration.

    Returns:
        A float between 0.0 and 1.0.

    Raises:
        ValueError: If the motors cannot lift the drone
            (weight > max_total_thrust_n).

    Example:
        >>> round(hover_throttle(1.2, 28.0), 3)
        0.42
    """
    raise NotImplementedError("TODO: hover_throttle")


def stick_to_tilt_deg(stick: float, max_tilt_deg: float = MAX_TILT_DEG) -> float:
    """Convert a normalized roll/pitch stick (-1 ... +1) to a lean angle.

    Args:
        stick: Normalized stick position from ``normalize_stick``.
        max_tilt_deg: Lean angle at full stick.

    Returns:
        Lean angle in degrees (positive = right for roll, forward for pitch).

    Example:
        >>> stick_to_tilt_deg(0.5)
        15.0
    """
    raise NotImplementedError("TODO: stick_to_tilt_deg")


def stick_to_yaw_rate(stick: float, max_rate_dps: float = MAX_YAW_RATE_DEG_S) -> float:
    """Convert a normalized yaw stick (-1 ... +1) to a turn rate (Section 7).

    Returns:
        Yaw rate in degrees per second (positive = clockwise seen from above).

    Example:
        >>> stick_to_yaw_rate(-1.0)
        -180.0
    """
    raise NotImplementedError("TODO: stick_to_yaw_rate")


def dial_to_camera_tilt_deg(
    dial: float,
    min_deg: float = CAMERA_TILT_MIN_DEG,
    max_deg: float = CAMERA_TILT_MAX_DEG,
) -> float:
    """Convert the normalized S1 dial (-1 ... +1) to a camera tilt angle.

    Use the two-point linear map (Section 2):
        -1.0 -> min_deg (-90, straight down)
        +1.0 -> max_deg (  0, horizon)

    Example:
        >>> dial_to_camera_tilt_deg(0.0)
        -45.0
    """
    raise NotImplementedError("TODO: dial_to_camera_tilt_deg")


def horizontal_acceleration(tilt_deg: float, g: float = GRAVITY) -> float:
    """Horizontal acceleration of a drone leaning at ``tilt_deg`` while
    holding altitude (Section 6): a = g * tan(theta).

    Example:
        >>> round(horizontal_acceleration(30.0), 2)
        5.66
    """
    raise NotImplementedError("TODO: horizontal_acceleration")


def thrust_for_level_flight(
    mass_kg: float,
    tilt_deg: float,
    g: float = GRAVITY,
) -> float:
    """Total thrust needed to hold altitude while leaning (Section 6).

    When the drone tilts, only the vertical component T*cos(theta) holds it
    up, so T = m * g / cos(theta).

    Example:
        >>> round(thrust_for_level_flight(1.2, 30.0), 2)
        13.59
    """
    raise NotImplementedError("TODO: thrust_for_level_flight")


def net_vertical_acceleration(
    thrust_n: float,
    mass_kg: float,
    tilt_deg: float = 0.0,
    g: float = GRAVITY,
) -> float:
    """Vertical acceleration from Newton's 2nd law (Sections 5 and 6).

    a_y = (T * cos(theta) - m * g) / m
    Positive means accelerating upward.

    Example:
        >>> round(net_vertical_acceleration(14.0, 1.2), 2)
        1.86
    """
    raise NotImplementedError("TODO: net_vertical_acceleration")


def update_altitude(
    altitude_m: float,
    velocity_mps: float,
    acceleration_mps2: float,
    dt_s: float,
) -> tuple[float, float]:
    """Advance altitude and vertical velocity by one time step (Section 3).

    Use the constant-acceleration kinematics equations:
        v_new = v + a * dt
        y_new = y + v * dt + 0.5 * a * dt^2

    Returns:
        ``(new_altitude_m, new_velocity_mps)``

    Example:
        >>> update_altitude(10.0, 0.0, -9.81, 1.0)
        (5.095, -9.81)
    """
    raise NotImplementedError("TODO: update_altitude")
