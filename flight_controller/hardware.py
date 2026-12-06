"""
Part 5 - Hardware interface.

These two functions connect the controller to the real drone.

Radio link: the RadioMaster T8L transmits over ExpressLRS (ELRS) 2.4 GHz to
an ELRS receiver on the drone. ELRS receivers send the channels to the
flight computer over a serial (UART) connection using the CRSF protocol
(typically 420000 baud). Each CRSF channel arrives as an 11-bit number
that must be converted to microseconds (about 988-2012 us).

Motors: the speed controllers (ESCs) accept PWM or DShot, depending on the
ESCs on the airframe. Confirm which hardware is on the airframe before
starting this part.

Keep all hardware-specific code in this file. Every other module must
work on a laptop with no drone attached, so it can be tested with pytest.
"""


def read_receiver_frame() -> list[int] | None:
    """Read the latest frame from the ExpressLRS receiver.

    Returns:
        A list of 10 integers (channel 1 at index 0), each in microseconds,
        in the channel order defined in ``config.Channel``.
        If no new frame has arrived since the last call, return the most
        recent frame. If no valid frame has arrived for
        ``FAILSAFE_TIMEOUT_S`` (or none has ever arrived), return ``None``
        so the controller enters failsafe.
    """
    raise NotImplementedError("TODO: read_receiver_frame (hardware specific)")


def write_motor_outputs(outputs: list[int]) -> None:
    """Send four integer pulse widths to the motor speed controllers.

    Args:
        outputs: ``[m1, m2, m3, m4]`` as returned by
            ``FlightController.update``. Motor order is defined in mixer.py.
    """
    raise NotImplementedError("TODO: write_motor_outputs (hardware specific)")
