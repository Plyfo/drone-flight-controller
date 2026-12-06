"""
Configuration constants for the flight controller.

This file is PROVIDED COMPLETE. Do not change the values unless your
instructor tells you to. Every other module imports its numbers from here
so that there are no "magic numbers" scattered through the code.

All channel values are integers measured in microseconds (us), the
standard pulse-width unit used by hobby radio-control (RC) receivers.
"""

from enum import IntEnum

# ---------------------------------------------------------------------------
# Radio channel layout (10 channels, numbered 1-10 like the transmitter)
# ---------------------------------------------------------------------------
NUM_CHANNELS = 10


class Channel(IntEnum):
    """Channel numbers as printed on the transmitter (1-based).

    A receiver frame is a Python list of 10 integers. Because Python lists
    start at index 0, channel N lives at ``frame[N - 1]``.
    """

    # Joystick channels (analog, continuous 1000-2000)
    ROLL = 1          # Right stick, left/right
    PITCH = 2         # Right stick, up/down
    THROTTLE = 3      # Left stick, up/down
    YAW = 4           # Left stick, left/right
    GIMBAL_TILT = 5   # Auxiliary joystick axis (camera tilt)

    # Button channels (digital: released = 1000, pressed = 2000)
    ARM = 6           # Press to arm / disarm the motors
    MODE = 7          # Press to cycle flight mode
    WIND_COMP = 8     # Press to toggle wind compensation (Bonus B)
    EMERGENCY_STOP = 9  # Hold to cut the motors immediately

    # System channel (set by the receiver, not by the pilot)
    LINK_STATUS = 10  # 1000 = radio link OK, 2000 = signal lost (failsafe)


JOYSTICK_CHANNELS = (
    Channel.ROLL,
    Channel.PITCH,
    Channel.THROTTLE,
    Channel.YAW,
    Channel.GIMBAL_TILT,
)
BUTTON_CHANNELS = (
    Channel.ARM,
    Channel.MODE,
    Channel.WIND_COMP,
    Channel.EMERGENCY_STOP,
)

# ---------------------------------------------------------------------------
# Pulse-width limits (integers, microseconds)
# ---------------------------------------------------------------------------
PWM_MIN = 1000    # Stick fully down / left, button released, motor off
PWM_MID = 1500    # Stick centered
PWM_MAX = 2000    # Stick fully up / right, button pressed, motor full power
PWM_HALF_RANGE = PWM_MAX - PWM_MID  # 500 us from center to either end

BUTTON_RELEASED = PWM_MIN
BUTTON_PRESSED = PWM_MAX
BUTTON_THRESHOLD = PWM_MID  # value > threshold means "pressed"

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
MAX_CLIMB_RATE_M_S = 3.0          # Used in altitude-hold mode
GIMBAL_MIN_DEG = -90.0            # Camera pointing straight down
GIMBAL_MAX_DEG = 0.0              # Camera pointing at the horizon

# How strongly full roll/pitch/yaw stick changes motor commands (0-1 scale)
ROLL_PITCH_AUTHORITY = 0.20
YAW_AUTHORITY = 0.15

# ---------------------------------------------------------------------------
# Motor output
# ---------------------------------------------------------------------------
MOTOR_OFF_PWM = PWM_MIN           # Motors stopped (disarmed)
MOTOR_IDLE_PWM = 1080             # Slowest spin while armed
FAILSAFE_THROTTLE_FACTOR = 0.90   # Failsafe: 90% of hover throttle -> slow descent

# ---------------------------------------------------------------------------
# Environment (used by the bonus sections)
# ---------------------------------------------------------------------------
SEA_LEVEL_AIR_DENSITY = 1.225     # kg/m^3
SCALE_HEIGHT_M = 8500.0           # m, used in the air-density formula
MPH_TO_MPS = 0.44704              # 1 mph = 0.44704 m/s (exact)
