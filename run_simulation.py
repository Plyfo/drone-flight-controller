"""
Bench simulation - run the controller with scripted RadioMaster T8L inputs.

No drone or radio is needed. Use this to watch the controller respond
before connecting real hardware.

    python run_simulation.py

Each row shows the 10 input channels and the 4 motor outputs.
"""

from flight_controller.config import Channel
from flight_controller.controller import FlightController

LOW = 988     # Switch up / button released / stick fully down
MID = 1500    # Stick centered / 3-position switch in the middle
HIGH = 2012   # Switch down / button pressed / stick fully up


def make_frame(**channels: int) -> list[int]:
    """A T8L frame at rest: sticks centered, throttle low, SE (arm) OFF,
    S1 dial centered, SB up (STABILIZE), SC middle (NORMAL), buttons released.

    Override any channel by name, e.g. ``make_frame(THROTTLE=1600)``.
    """
    frame = [MID, MID, LOW, MID, LOW, MID, LOW, MID, LOW, LOW]
    for name, value in channels.items():
        frame[Channel[name] - 1] = value
    return frame


def armed(**channels: int) -> list[int]:
    """Same as ``make_frame`` with the SE arm switch ON."""
    return make_frame(ARM=HIGH, **channels)


SCRIPT = [
    ("Power on, everything idle", make_frame()),
    ("Flip SE to arm", armed()),
    ("Throttle to 60%", armed(THROTTLE=1600)),
    ("Roll right half stick", armed(THROTTLE=1600, ROLL=1750)),
    ("Pitch forward half stick", armed(THROTTLE=1600, PITCH=1750)),
    ("Yaw right full stick", armed(THROTTLE=1600, YAW=2000)),
    ("Stick wobble inside deadband", armed(THROTTLE=1600, ROLL=1510)),
    ("SC down: SPORT rates, roll half", armed(THROTTLE=1600, ROLL=1750, RATE_PROFILE=HIGH)),
    ("SB middle: ALTITUDE_HOLD", armed(THROTTLE=1600, FLIGHT_MODE=MID)),
    ("Signal lost (no frame)", None),
    ("Signal back", armed(THROTTLE=1600, FLIGHT_MODE=MID)),
    ("SD pressed: EMERGENCY STOP", armed(THROTTLE=1600, FLIGHT_MODE=MID, EMERGENCY_STOP=HIGH)),
]


def main() -> None:
    fc = FlightController()
    header = f"{'step':<34} {'CH1-CH10':<62} {'M1-M4':<24} armed  mode"
    print(header)
    print("-" * len(header))
    for label, frame in SCRIPT:
        outputs = fc.update(frame)
        shown = str(frame) if frame is not None else "None (link lost)"
        print(
            f"{label:<34} {shown:<62} {str(outputs):<24} "
            f"{str(fc.armed):<6} {fc.mode.name}"
        )


if __name__ == "__main__":
    main()
