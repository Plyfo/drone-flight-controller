"""
Configuration constants for the flight controller.

Radio: RadioMaster T8L (ExpressLRS 2.4 GHz, 10 channels, Mode 2 sticks).

Every other module imports its numbers from here so that there are no
"magic numbers" scattered through the code. Change a value here and the
whole controller picks it up.

All channel values are integers measured in microseconds (us), the
standard pulse-width unit used by hobby radio-control (RC) receivers.
"""

from enum import IntEnum

# ---------------------------------------------------------------------------
# Radio channel layout: RadioMaster T8L, 10 channels, AETR order
#
# The T8L has no screen. Set its channel map in the RadioMaster web
# configurator (USB-C) so that it matches this table exactly.
# ---------------------------------------------------------------------------
NUM_CHANNELS = 10


class Channel(IntEnum):
    """Channel numbers as shown in the T8L web configurator (1-based).

    A receiver frame is a Python list of 10 integers. Because Python lists
    start at index 0, channel N lives at ``frame[N - 1]``.
    """

    # Gimbals (Hall-effect sticks, Mode 2)
    ROLL = 1            # Right stick, left/right       (Aileron)
    PITCH = 2           # Right stick, up/down          (Elevator)
    THROTTLE = 3        # Left stick, up/down           (Throttle, no spring)
    YAW = 4             # Left stick, left/right        (Rudder)

    # Switches, dial and buttons
    ARM = 5             # SE - 2-position latching switch (AUX1)
    CAMERA_TILT = 6     # S1 - rotary dial on top of the radio (AUX2)
    FLIGHT_MODE = 7     # SB - 3-position switch (AUX3)
    RATE_PROFILE = 8    # SC - 3-position switch (AUX4)
    EMERGENCY_STOP = 9  # SD - momentary push button (AUX5)
    WIND_COMP = 10      # SA - momentary push button (AUX6), Bonus B


STICK_CHANNELS = (Channel.ROLL, Channel.PITCH, Channel.THROTTLE, Channel.YAW)
DIAL_CHANNELS = (Channel.CAMERA_TILT,)
SWITCH_CHANNELS = (Channel.ARM, Channel.FLIGHT_MODE, Channel.RATE_PROFILE)
BUTTON_CHANNELS = (Channel.EMERGENCY_STOP, Channel.WIND_COMP)

# ---------------------------------------------------------------------------
# Channel value limits (integers, microseconds)
# ---------------------------------------------------------------------------
# ExpressLRS (CRSF protocol) sends slightly more than 1000-2000 at the ends
# of stick travel: about 988 to 2012 us. Frames inside this range are valid.
RX_MIN = 988
RX_MAX = 2012

# The controller works in the standard 1000-2000 range. Values outside it
# are clamped when they are normalized.
PWM_MIN = 1000    # Stick fully down / left, motor off
PWM_MID = 1500    # Stick centered
PWM_MAX = 2000    # Stick fully up / right, motor full power
PWM_HALF_RANGE = PWM_MAX - PWM_MID  # 500 us from center to either end

# 2-position switch (SE) and push buttons (SA, SD): above 1500 = ON / pressed
BUTTON_THRESHOLD = PWM_MID

# 3-position switches (SB, SC): low ~988, middle ~1500, high ~2012
SWITCH_LOW_MAX = 1300    # value < 1300  -> position 0 (up / away from pilot)
SWITCH_HIGH_MIN = 1700   # value > 1700  -> position 2 (down / toward pilot)
#                          otherwise     -> position 1 (middle)

# Sticks never rest at exactly 1500. Values within +/- DEADBAND_US of the
# center are treated as centered.
DEADBAND_US = 20

# The throttle stick must be at or below this value before the drone may arm.
ARM_THROTTLE_MAX = 1050

# ---------------------------------------------------------------------------
# Control loop
# ---------------------------------------------------------------------------
LOOP_RATE_HZ = 50                 # Controller runs 50 times per second
LOOP_PERIOD_S = 1.0 / LOOP_RATE_HZ  # dt = 0.02 s

# ---------------------------------------------------------------------------
# Physical properties of the drone (quadcopter, "X" frame)
# ---------------------------------------------------------------------------
GRAVITY = 9.81                    # m/s^2
DRONE_MASS_KG = 1.2               # kg, including battery
NUM_MOTORS = 4
MAX_THRUST_PER_MOTOR_N = 7.0      # N, at full throttle, sea level
MAX_TOTAL_THRUST_N = NUM_MOTORS * MAX_THRUST_PER_MOTOR_N  # 28.0 N
ARM_LENGTH_M = 0.125              # m, center of drone to motor shaft
DRAG_AREA_M2 = 0.04               # m^2, drag coefficient x frontal area (Cd*A)

# ---------------------------------------------------------------------------
# Pilot "feel" limits: what full stick deflection means
# ---------------------------------------------------------------------------
MAX_TILT_DEG = 30.0               # Full roll / pitch stick = 30 degree lean
MAX_YAW_RATE_DEG_S = 180.0        # Full yaw stick = half a turn per second

# Rate profiles selected with switch SC (CH8): (max tilt deg, max yaw deg/s)
# Position 0 = SMOOTH, 1 = NORMAL, 2 = SPORT. NORMAL matches the values above.
RATE_PROFILE_LIMITS = (
    (15.0, 90.0),    # SMOOTH - gentle, for learning and filming
    (30.0, 180.0),   # NORMAL
    (45.0, 270.0),   # SPORT  - fast, for experienced pilots
)
MAX_CLIMB_RATE_M_S = 3.0          # Used in altitude-hold mode
CAMERA_TILT_MIN_DEG = -90.0       # S1 dial fully left: camera straight down
CAMERA_TILT_MAX_DEG = 0.0         # S1 dial fully right: camera at the horizon

# How strongly full roll/pitch/yaw stick changes motor commands (0-1 scale)
ROLL_PITCH_AUTHORITY = 0.20
YAW_AUTHORITY = 0.15

# ---------------------------------------------------------------------------
# Motor output
# ---------------------------------------------------------------------------
MOTOR_OFF_PWM = PWM_MIN           # Motors stopped (disarmed)
MOTOR_IDLE_PWM = 1080             # Slowest spin while armed
FAILSAFE_THROTTLE_FACTOR = 0.90   # Failsafe: 90% of hover throttle -> slow descent

# ExpressLRS sends a new frame many times per loop. If no valid frame has
# arrived for this long, the radio link is considered lost (failsafe).
FAILSAFE_TIMEOUT_S = 0.25

# ---------------------------------------------------------------------------
# Environment (used by the bonus sections)
# ---------------------------------------------------------------------------
SEA_LEVEL_AIR_DENSITY = 1.225     # kg/m^3
SCALE_HEIGHT_M = 8500.0           # m, used in the air-density formula
MPH_TO_MPS = 0.44704              # 1 mph = 0.44704 m/s (exact)
