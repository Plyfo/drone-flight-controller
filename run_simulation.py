"""
Bench simulation - run the controller with scripted stick and button inputs.

No drone or radio is needed. Use this to watch your controller respond
before connecting real hardware.

    python run_simulation.py

Each row shows the 10 input channels and the 4 motor outputs.
"""

from flight_controller.config import Channel
from flight_controller.controller import FlightController

CENTER = 1500
LOW = 1000
HIGH = 2000


def make_frame(**channels: int) -> list[int]:
    """Build a frame with sticks centered, throttle low and buttons released.

    Override any channel by name, e.g. ``make_frame(THROTTLE=1600)``.
    """
    frame = [CENTER, CENTER, LOW, CENTER, CENTER, LOW, LOW, LOW, LOW, LOW]
    for name, value in channels.items():
        frame[Channel[name] - 1] = value
    return frame


SCRIPT = [
    ("Power on, everything idle", make_frame()),
    ("Press ARM", make_frame(ARM=HIGH)),
    ("Release ARM", make_frame()),
    ("Throttle to 60%", make_frame(THROTTLE=1600)),
    ("Roll right half stick", make_frame(THROTTLE=1600, ROLL=1750)),
    ("Pitch forward half stick", make_frame(THROTTLE=1600, PITCH=1750)),
    ("Yaw right full stick", make_frame(THROTTLE=1600, YAW=2000)),
    ("Stick wobble inside deadband", make_frame(THROTTLE=1600, ROLL=1510)),
    ("Press MODE", make_frame(THROTTLE=1600, MODE=HIGH)),
    ("Signal lost (CH10)", make_frame(THROTTLE=1600, LINK_STATUS=HIGH)),
    ("Signal back", make_frame(THROTTLE=1600)),
    ("EMERGENCY STOP held", make_frame(THROTTLE=1600, EMERGENCY_STOP=HIGH)),
]


def main() -> None:
    fc = FlightController()
    header = f"{'step':<30} {'CH1-CH10':<62} {'M1-M4':<24} armed  mode"
    print(header)
    print("-" * len(header))
    for label, frame in SCRIPT:
        outputs = fc.update(frame)
        print(
            f"{label:<30} {str(frame):<62} {str(outputs):<24} "
            f"{str(fc.armed):<6} {fc.mode.name}"
        )


if __name__ == "__main__":
    main()
