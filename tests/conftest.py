"""Shared test helpers."""

import pytest

from flight_controller.config import Channel


def build_frame(**channels: int) -> list[int]:
    """Sticks centered, throttle low, buttons released, link OK."""
    frame = [1500, 1500, 1000, 1500, 1500, 1000, 1000, 1000, 1000, 1000]
    for name, value in channels.items():
        frame[Channel[name] - 1] = value
    return frame


@pytest.fixture
def frame_builder():
    return build_frame
