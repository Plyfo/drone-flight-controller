"""Shared test helpers."""

import pytest

from flight_controller.config import Channel

LOW = 988     # ExpressLRS value for a switch up / button released / stick fully down
MID = 1500
HIGH = 2012   # ExpressLRS value for a switch down / button pressed / stick fully up


def build_frame(**channels: int) -> list[int]:
    """A T8L frame at rest: sticks centered, throttle low, SE (arm) OFF,
    S1 dial centered, SB up (STABILIZE), SC middle (NORMAL), buttons released.
    """
    frame = [MID, MID, LOW, MID, LOW, MID, LOW, MID, LOW, LOW]
    for name, value in channels.items():
        frame[Channel[name] - 1] = value
    return frame


@pytest.fixture
def frame_builder():
    return build_frame
