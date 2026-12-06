"""
Part 1 - Reading and conditioning the radio channels.

The ExpressLRS receiver paired with the RadioMaster T8L delivers a
*frame*: a list of 10 integers, one per channel, each roughly between
988 and 2012 microseconds. The functions in this module turn
those raw integers into clean numbers the rest of the controller can use.

Reference: docs/PHYSICS_EQUATION_SHEET.md, Section 2 (Linear Mapping).
"""

from flight_controller.config import (
    DEADBAND_US,
    NUM_CHANNELS,
    PWM_HALF_RANGE,
    PWM_MAX,
    PWM_MID,
    PWM_MIN,
    RX_MAX,
    RX_MIN,
)


def validate_frame(frame: list[int]) -> bool:
    """Check that a receiver frame is safe to use.

    A valid frame:
      * is a list containing exactly ``NUM_CHANNELS`` (10) values,
      * contains only ``int`` values (not ``float``, not ``str``),
      * has every value between ``RX_MIN`` (988) and ``RX_MAX`` (2012)
        inclusive. ExpressLRS sends slightly past 1000-2000 at the ends of
        stick travel, so those values are still valid.

    ``None`` (no frame received) is not a valid frame.

    Args:
        frame: Raw values from the receiver.

    Returns:
        ``True`` if the frame is valid, otherwise ``False``.
        This function must never raise an exception.

    Example:
        >>> validate_frame([1500] * 10)
        True
        >>> validate_frame([1500] * 9)
        False
        >>> validate_frame(None)
        False
    """
    raise NotImplementedError("TODO: validate_frame")


def get_channel(frame: list[int], channel: int) -> int:
    """Return the value of one channel from a frame.

    Channels are numbered 1-10 (like the transmitter), but Python lists
    are indexed 0-9.

    Args:
        frame: A valid receiver frame.
        channel: Channel number from 1 to 10 (you may pass a ``Channel``).

    Returns:
        The integer value of that channel.

    Raises:
        ValueError: If ``channel`` is not between 1 and 10.

    Example:
        >>> get_channel([1100, 1200, 1300, 1400, 1500,
        ...              1600, 1700, 1800, 1900, 2000], 3)
        1300
    """
    raise NotImplementedError("TODO: get_channel")


def clamp(value: float, low: float, high: float) -> float:
    """Limit ``value`` so that ``low <= result <= high``.

    Args:
        value: The number to limit.
        low: Smallest allowed result.
        high: Largest allowed result.

    Returns:
        ``low`` if value is below the range, ``high`` if above it,
        otherwise ``value`` unchanged. The result keeps the type of the
        value that is returned (an int stays an int).

    Example:
        >>> clamp(2150, 1000, 2000)
        2000
    """
    raise NotImplementedError("TODO: clamp")


def apply_deadband(
    value_us: int,
    center_us: int = PWM_MID,
    deadband_us: int = DEADBAND_US,
) -> int:
    """Snap a stick value to center when it is *close* to center.

    Physical sticks wobble a few microseconds around 1500 even when the
    pilot is not touching them. Without a deadband, the drone would drift.

    Args:
        value_us: Raw stick value in microseconds.
        center_us: The center value (normally 1500).
        deadband_us: Half-width of the dead zone (normally 20).

    Returns:
        ``center_us`` if ``abs(value_us - center_us) <= deadband_us``,
        otherwise ``value_us`` unchanged.

    Example:
        >>> apply_deadband(1512)
        1500
        >>> apply_deadband(1560)
        1560
    """
    raise NotImplementedError("TODO: apply_deadband")


def normalize_stick(value_us: int) -> float:
    """Convert a centered stick or dial (roll, pitch, yaw, S1) to -1.0 ... +1.0.

    Mapping (Equation Sheet, Section 2):
        1000 us -> -1.0
        1500 us ->  0.0
        2000 us -> +1.0

    Args:
        value_us: Stick value in microseconds.

    Returns:
        A float between -1.0 and +1.0. ExpressLRS can send 988-2012, so
        values outside 1000-2000 must be clamped to keep the result in range.

    Example:
        >>> normalize_stick(1750)
        0.5
    """
    raise NotImplementedError("TODO: normalize_stick")


def normalize_throttle(value_us: int) -> float:
    """Convert the throttle stick to 0.0 ... 1.0.

    Mapping (Equation Sheet, Section 2):
        1000 us -> 0.0   (no power)
        2000 us -> 1.0   (full power)

    Args:
        value_us: Throttle value in microseconds.

    Returns:
        A float between 0.0 and 1.0 (clamped).

    Example:
        >>> normalize_throttle(1250)
        0.25
    """
    raise NotImplementedError("TODO: normalize_throttle")
