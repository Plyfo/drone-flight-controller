"""
BONUS B - Wind compensation from a forecast.

Example forecast:  "Denver: wind from the NORTH at 4 mph."

Wind pushes the drone downwind. To stay in place the drone must lean
INTO the wind just enough that the horizontal part of its thrust cancels
the drag force. This module turns a forecast into roll and pitch channel
offsets (integers, in microseconds) that are added to the pilot's sticks.

Read docs/BONUS_B_WIND_COMPENSATION.md before starting.

Coordinate frames used here:
    World frame:  x = EAST, y = NORTH  (like a map)
    Body frame:   forward = direction the nose points, right = right side
    Heading:      degrees clockwise from north (0 = N, 90 = E, 180 = S)
"""

import math  # noqa: F401  (you will need this)
from dataclasses import dataclass

from flight_controller.config import (  # noqa: F401
    DRAG_AREA_M2,
    DRONE_MASS_KG,
    GRAVITY,
    MAX_TILT_DEG,
    PWM_HALF_RANGE,
    SCALE_HEIGHT_M,
    SEA_LEVEL_AIR_DENSITY,
)


@dataclass
class WindReport:
    """A wind forecast (provided complete).

    ``from_direction`` is where the wind is coming FROM, as a compass
    point ("N", "NE", "ENE", ...) or a number of degrees.
    """

    location: str
    speed_mph: float
    from_direction: str | float
    altitude_m: float = 0.0


# Denver, CO: wind from the north at 4 mph. Denver is about 1609 m
# (one mile) above sea level.
DENVER_EXAMPLE = WindReport(
    location="Denver, CO",
    speed_mph=4.0,
    from_direction="N",
    altitude_m=1609.0,
)

COMPASS_POINTS = (
    "N", "NNE", "NE", "ENE", "E", "ESE", "SE", "SSE",
    "S", "SSW", "SW", "WSW", "W", "WNW", "NW", "NNW",
)


def compass_to_degrees(direction: str | float) -> float:
    """Convert a compass point to degrees clockwise from north.

    The 16 points in ``COMPASS_POINTS`` are 22.5 degrees apart.
    Accept upper or lower case. If a number is passed in, return it as a
    float in the range 0 <= result < 360.

    Raises:
        ValueError: For text that is not one of the 16 compass points.

    Example:
        >>> compass_to_degrees("N")
        0.0
        >>> compass_to_degrees("sw")
        225.0
    """
    raise NotImplementedError("TODO: compass_to_degrees")


def wind_velocity_vector(speed_mps: float, from_deg: float) -> tuple[float, float]:
    """World-frame wind velocity (east, north) in m/s (Equation Sheet, Sec. 4).

    A wind FROM the north blows TOWARD the south, so the air moves in the
    direction ``from_deg + 180``. For a direction ``phi`` measured clockwise
    from north, the components are:

        east  = speed * sin(phi)
        north = speed * cos(phi)

    Example:
        >>> e, n = wind_velocity_vector(2.0, 0.0)   # from the north
        >>> round(e, 6), round(n, 6)
        (0.0, -2.0)
    """
    raise NotImplementedError("TODO: wind_velocity_vector")


def air_density(altitude_m: float) -> float:
    """Approximate air density at an altitude (Equation Sheet, Section 8).

        rho = rho_0 * e^(-h / H)

    Example:
        >>> round(air_density(1609.0), 3)
        1.014
    """
    raise NotImplementedError("TODO: air_density")


def drag_force(
    speed_mps: float,
    rho: float,
    drag_area_m2: float = DRAG_AREA_M2,
) -> float:
    """Aerodynamic drag, F = 1/2 * rho * (Cd*A) * v^2 (Section 8).

    Example:
        >>> round(drag_force(10.0, 1.225), 3)
        2.45
    """
    raise NotImplementedError("TODO: drag_force")


def compensation_tilt_deg(
    drag_n: float,
    mass_kg: float = DRONE_MASS_KG,
    g: float = GRAVITY,
) -> float:
    """Lean angle whose horizontal thrust exactly cancels the drag.

    Vertical:   T cos(theta) = m g
    Horizontal: T sin(theta) = F_drag
    Divide:     tan(theta)   = F_drag / (m g)

    Example:
        >>> round(compensation_tilt_deg(11.772), 1)   # drag equal to weight
        45.0
    """
    raise NotImplementedError("TODO: compensation_tilt_deg")


def world_to_body(
    east: float,
    north: float,
    heading_deg: float,
) -> tuple[float, float]:
    """Rotate a world (east, north) vector into the body (forward, right) frame.

        forward =  north * cos(psi) + east * sin(psi)
        right   =  east  * cos(psi) - north * sin(psi)

    where ``psi`` is the heading.

    Example:
        >>> f, r = world_to_body(0.0, 1.0, 90.0)   # north vector, facing east
        >>> round(f, 6), round(r, 6)
        (0.0, -1.0)
    """
    raise NotImplementedError("TODO: world_to_body")


def tilt_to_channel_offset(tilt_deg: float, max_tilt_deg: float = MAX_TILT_DEG) -> int:
    """Convert a lean angle to a stick offset in microseconds.

    Full stick (500 us from center) equals ``max_tilt_deg``, so
        offset = tilt / max_tilt * 500
    Round to the nearest integer and limit to -500 ... +500.

    Example:
        >>> tilt_to_channel_offset(15.0)
        250
    """
    raise NotImplementedError("TODO: tilt_to_channel_offset")


def wind_trim_offsets(report: WindReport, heading_deg: float) -> tuple[int, int]:
    """Full pipeline: forecast + current heading -> (roll_us, pitch_us).

    Steps:
      1. Convert speed to m/s and direction to degrees.
      2. Find the drag force using the air density at ``report.altitude_m``.
      3. The drone must push AGAINST the wind: the compensation direction
         is ``from_deg`` (toward where the wind comes from).
      4. Split the compensation force into world (east, north) components,
         then rotate into the body frame with ``world_to_body``.
      5. Convert the forward part to a PITCH tilt and the right part to a
         ROLL tilt using ``compensation_tilt_deg`` (keep the sign!).
      6. Convert each tilt to a channel offset.

    Returns:
        ``(roll_offset_us, pitch_offset_us)`` as integers.

    Example (Denver, facing north, wind from the north):
        >>> wind_trim_offsets(DENVER_EXAMPLE, 0.0)
        (0, 5)
    """
    raise NotImplementedError("TODO: wind_trim_offsets")
