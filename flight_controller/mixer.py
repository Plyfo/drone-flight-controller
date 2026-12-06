"""
Part 3 - Motor mixing.

A quadcopter has no rudder or ailerons. It steers only by spinning some
motors faster than others. The *mixer* combines throttle, roll, pitch and
yaw commands into four individual motor commands.

Motor layout ("X" frame, viewed from above, nose pointing up the page):

            FRONT
      M1 (CW)     M2 (CCW)
           \\     /
            \\   /
             [ ]
            /   \\
           /     \\
      M4 (CCW)    M3 (CW)
            REAR

    M1 = front-left   spins clockwise          (CW)
    M2 = front-right  spins counter-clockwise  (CCW)
    M3 = rear-right   spins clockwise          (CW)
    M4 = rear-left    spins counter-clockwise  (CCW)

Sign conventions:
    roll  > 0  -> roll RIGHT  (left motors push harder)
    pitch > 0  -> pitch FORWARD / nose down (rear motors push harder)
    yaw   > 0  -> turn CLOCKWISE seen from above (CCW motors push harder;
                  see Equation Sheet Section 7, Newton's 3rd law)

Reference: docs/PHYSICS_EQUATION_SHEET.md, Section 7 (Torque).
"""

from flight_controller.config import PWM_MAX, PWM_MIN


def mix_quad_x(
    throttle: float,
    roll: float,
    pitch: float,
    yaw: float,
) -> tuple[float, float, float, float]:
    """Combine the four commands into four motor commands.

    Use these mixing equations, then clamp every result to 0.0 ... 1.0:

        M1 = throttle + roll - pitch - yaw
        M2 = throttle - roll - pitch + yaw
        M3 = throttle - roll + pitch - yaw
        M4 = throttle + roll + pitch + yaw

    Args:
        throttle: Collective power, 0.0 ... 1.0.
        roll: Roll command (already scaled by ROLL_PITCH_AUTHORITY).
        pitch: Pitch command (already scaled by ROLL_PITCH_AUTHORITY).
        yaw: Yaw command (already scaled by YAW_AUTHORITY).

    Returns:
        ``(m1, m2, m3, m4)`` each between 0.0 and 1.0.

    Example:
        >>> mix_quad_x(0.5, 0.0, 0.0, 0.0)
        (0.5, 0.5, 0.5, 0.5)
    """
    raise NotImplementedError("TODO: mix_quad_x")


def motor_to_pwm(command: float) -> int:
    """Convert a motor command (0.0 ... 1.0) to an integer pulse width.

    Mapping (Equation Sheet, Section 2):
        0.0 -> 1000 us
        1.0 -> 2000 us

    Round to the nearest whole microsecond and clamp to 1000 ... 2000.
    The return value MUST be an ``int``.

    Example:
        >>> motor_to_pwm(0.42)
        1420
    """
    raise NotImplementedError("TODO: motor_to_pwm")
