"""
Part 4 - The flight controller.

``FlightController`` ties everything together. Once per control loop
(50 times per second) the program calls ``update(frame)`` with the latest
frame from the T8L's ExpressLRS receiver, and ``update`` returns the four
motor pulse widths.

    receiver frame (10 ints, or None if the link is lost)
            |
            v
    validate_frame ---- invalid / None ----> failsafe
            |
            v
    process_switches  (CH5 SE arm, CH7 SB mode, CH8 SC rates,
            |          CH9 SD e-stop, CH10 SA wind)
            v
    compute_setpoints (CH1-CH4 sticks, CH6 S1 dial)
            |
            v
    mix_quad_x -> motor_to_pwm -> [M1, M2, M3, M4] (4 ints)
"""

from dataclasses import dataclass
from enum import Enum

# The imports below are everything this module needs. Some are only used
# by the bonus sections.
from flight_controller.channels import (  # noqa: F401
    apply_deadband,
    get_channel,
    normalize_stick,
    normalize_throttle,
    validate_frame,
)
from flight_controller.config import (  # noqa: F401
    ARM_THROTTLE_MAX,
    BUTTON_THRESHOLD,
    DRONE_MASS_KG,
    FAILSAFE_THROTTLE_FACTOR,
    MAX_TILT_DEG,
    MAX_TOTAL_THRUST_N,
    MAX_YAW_RATE_DEG_S,
    MOTOR_IDLE_PWM,
    MOTOR_OFF_PWM,
    NUM_MOTORS,
    RATE_PROFILE_LIMITS,
    ROLL_PITCH_AUTHORITY,
    SWITCH_HIGH_MIN,
    SWITCH_LOW_MAX,
    YAW_AUTHORITY,
    Channel,
)
from flight_controller.mixer import mix_quad_x, motor_to_pwm  # noqa: F401
from flight_controller.physics import (  # noqa: F401
    dial_to_camera_tilt_deg,
    hover_throttle,
    stick_to_tilt_deg,
    stick_to_yaw_rate,
)


class FlightMode(Enum):
    """Flight modes, selected by the 3-position switch SB (CH7).

    The value is the switch position: 0 = up, 1 = middle, 2 = down.
    """

    STABILIZE = 0       # Sticks control lean angle and throttle directly
    ALTITUDE_HOLD = 1   # Throttle stick controls climb rate
    POSITION_HOLD = 2   # Drone holds its spot when sticks are centered


class RateProfile(Enum):
    """Stick sensitivity, selected by the 3-position switch SC (CH8).

    The value is the switch position and also the index into
    ``RATE_PROFILE_LIMITS`` in config.py.
    """

    SMOOTH = 0   # 15 degree max lean,  90 deg/s max yaw
    NORMAL = 1   # 30 degree max lean, 180 deg/s max yaw
    SPORT = 2    # 45 degree max lean, 270 deg/s max yaw


@dataclass
class Setpoints:
    """What the pilot is asking the drone to do."""

    roll_deg: float = 0.0        # Desired lean right (+) / left (-)
    pitch_deg: float = 0.0       # Desired lean forward (+) / back (-)
    yaw_rate_dps: float = 0.0    # Desired turn rate, clockwise (+)
    throttle: float = 0.0        # Collective power, 0.0 ... 1.0
    camera_tilt_deg: float = 0.0  # Camera tilt, -90 (down) ... 0 (horizon)


def is_switch_on(value_us: int) -> bool:
    """Return ``True`` if a 2-position switch (SE) or push button (SA, SD)
    reads as ON / pressed.

    A channel is ON when its value is strictly greater than
    ``BUTTON_THRESHOLD`` (1500).

    Example:
        >>> is_switch_on(2012)
        True
        >>> is_switch_on(988)
        False
    """
    raise NotImplementedError("TODO: is_switch_on")


def switch_position(value_us: int) -> int:
    """Return the position of a 3-position switch (SB, SC).

        value < SWITCH_LOW_MAX (1300)   -> 0  (up)
        value > SWITCH_HIGH_MIN (1700)  -> 2  (down)
        anything else                   -> 1  (middle)

    Example:
        >>> switch_position(988), switch_position(1500), switch_position(2012)
        (0, 1, 2)
    """
    raise NotImplementedError("TODO: switch_position")


def is_rising_edge(previous_us: int, current_us: int) -> bool:
    """Return ``True`` only on the loop where a switch or button turns ON.

    The controller runs 50 times per second, so a single press lasts many
    loops. Actions such as arming or toggling wind compensation must happen
    ONCE per press, which means detecting the change from OFF -> ON.

    Example:
        >>> is_rising_edge(988, 2012)
        True
        >>> is_rising_edge(2012, 2012)
        False
    """
    raise NotImplementedError("TODO: is_rising_edge")


class FlightController:
    """Converts T8L receiver frames into motor commands.

    The constructor sets up the controller state; the methods below do the work.
    """

    def __init__(self) -> None:
        self.armed: bool = False
        self.mode: FlightMode = FlightMode.STABILIZE
        self.rate_profile: RateProfile = RateProfile.NORMAL
        self.wind_compensation: bool = False
        self.failsafe_active: bool = False
        self.heading_deg: float = 0.0   # From the compass; 0 = facing north
        self.wind_report = None         # Set to a WindReport for Bonus B
        self._previous_frame: list[int] | None = None

    # ------------------------------------------------------------------
    # Switches, dial and buttons (CH5 - CH10)
    # ------------------------------------------------------------------
    def can_arm(self, frame: list[int]) -> bool:
        """Return ``True`` if it is safe to arm the motors.

        Both conditions must be true:
          1. Throttle (CH3) is at or below ``ARM_THROTTLE_MAX``.
          2. Emergency stop button SD (CH9) is NOT pressed.
        """
        raise NotImplementedError("TODO: FlightController.can_arm")

    def process_switches(self, frame: list[int]) -> None:
        """Update the controller state from CH5 and CH7-CH10.

        Rules, applied in this order:
          1. SD EMERGENCY_STOP (CH9): while pressed, ``self.armed`` becomes
             ``False``. This is checked every loop, not just on the edge.
          2. SE ARM (CH5):
               * switch OFF -> ``self.armed = False`` (every loop).
               * rising edge (OFF -> ON) and ``can_arm(frame)`` -> arm.
             Because arming needs a rising edge, a pilot who hits the
             emergency stop must flip SE OFF and ON again to re-arm. The
             same rule stops the drone arming at power-on if SE was
             already ON.
          3. SB FLIGHT_MODE (CH7): ``self.mode`` = the ``FlightMode`` whose
             value equals ``switch_position`` of CH7.
          4. SC RATE_PROFILE (CH8): ``self.rate_profile`` = the
             ``RateProfile`` whose value equals ``switch_position`` of CH8.
          5. SA WIND_COMP (CH10, rising edge): toggle
             ``self.wind_compensation``.
          6. Save ``frame`` as ``self._previous_frame`` for the next loop.

        On the very first call (``self._previous_frame is None``) there is
        no previous frame, so no rising edges can be detected. Rules 1-4
        still apply on the first call.
        """
        raise NotImplementedError("TODO: FlightController.process_switches")

    # ------------------------------------------------------------------
    # Sticks and dial (CH1 - CH4, CH6)
    # ------------------------------------------------------------------
    def compute_setpoints(self, frame: list[int]) -> Setpoints:
        """Turn the four sticks and the S1 dial into a ``Setpoints`` object.

        For ROLL, PITCH and YAW: apply the deadband first, then normalize
        to -1 ... +1, then convert with the physics helpers, using the max
        tilt and max yaw rate of the current rate profile:
            max_tilt, max_yaw = RATE_PROFILE_LIMITS[self.rate_profile.value]

        For THROTTLE: normalize to 0 ... 1 (no deadband; there is no center).

        For CAMERA_TILT (S1 dial): normalize to -1 ... +1 (no deadband),
        then convert with ``dial_to_camera_tilt_deg``.

        Bonus B: if ``self.wind_compensation`` is ``True`` and
        ``self.wind_report`` is set, add the wind trim offsets to the ROLL
        and PITCH channel values after applying the deadband (then clamp
        to 1000-2000 before normalizing).
        """
        raise NotImplementedError("TODO: FlightController.compute_setpoints")

    # ------------------------------------------------------------------
    # Main loop
    # ------------------------------------------------------------------
    def failsafe_outputs(self) -> list[int]:
        """Motor outputs to use when the radio link is lost.

        If disarmed: all four motors at ``MOTOR_OFF_PWM``.
        If armed: all four motors at the same value, equal to
        ``FAILSAFE_THROTTLE_FACTOR * hover_throttle(...)`` converted with
        ``motor_to_pwm``. This lets the drone sink slowly instead of falling.

        Returns:
            A list of 4 integers.
        """
        raise NotImplementedError("TODO: FlightController.failsafe_outputs")

    def update(self, frame: list[int] | None) -> list[int]:
        """Run one control loop and return the four motor pulse widths.

        ``frame`` is ``None`` when ``hardware.read_receiver_frame`` has not
        received a valid frame for ``FAILSAFE_TIMEOUT_S`` (link lost).

        Steps:
          1. If ``validate_frame(frame)`` is ``False``: set
             ``self.failsafe_active = True`` and return ``failsafe_outputs()``.
          2. Otherwise set ``self.failsafe_active = False``.
          3. ``process_switches(frame)``.
          4. If not armed: return ``[MOTOR_OFF_PWM] * 4``.
          5. ``setpoints = compute_setpoints(frame)``.
          6. Scale the commands for the mixer. They are scaled against the
             NORMAL profile, so SPORT gives stronger and SMOOTH gentler
             control:
                 roll  = (roll_deg  / MAX_TILT_DEG)       * ROLL_PITCH_AUTHORITY
                 pitch = (pitch_deg / MAX_TILT_DEG)       * ROLL_PITCH_AUTHORITY
                 yaw   = (yaw_rate  / MAX_YAW_RATE_DEG_S) * YAW_AUTHORITY
          7. ``mix_quad_x`` -> ``motor_to_pwm`` for each motor.
          8. Because the drone is armed, raise any value below
             ``MOTOR_IDLE_PWM`` up to ``MOTOR_IDLE_PWM``.

        Returns:
            ``[m1, m2, m3, m4]`` - a list of 4 integers.
        """
        raise NotImplementedError("TODO: FlightController.update")
