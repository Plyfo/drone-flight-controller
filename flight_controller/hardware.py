"""
Part 5 - Hardware interface.

These two functions connect the controller to the real drone. Their
contents depend on the receiver protocol and motor drivers on your
airframe (for example iBUS, SBUS or PPM for the receiver, and PWM or
DShot for the motor speed controllers). Ask your instructor which
hardware you are using before starting this part.

Keep all hardware-specific code in this file. Every other module must
work on a laptop with no drone attached, so it can be tested with pytest.
"""


def read_receiver_frame() -> list[int]:
    """Read one complete frame from the radio receiver.

    Returns:
        A list of 10 integers (channel 1 at index 0), each in microseconds.
        If no new frame has arrived since the last call, return the most
        recent frame. If no frame has EVER been received, return a frame
        with CH10 (LINK_STATUS) set to 2000 so the controller enters
        failsafe.
    """
    raise NotImplementedError("TODO: read_receiver_frame (hardware specific)")


def write_motor_outputs(outputs: list[int]) -> None:
    """Send four integer pulse widths to the motor speed controllers.

    Args:
        outputs: ``[m1, m2, m3, m4]`` as returned by
            ``FlightController.update``. Motor order is defined in mixer.py.
    """
    raise NotImplementedError("TODO: write_motor_outputs (hardware specific)")
