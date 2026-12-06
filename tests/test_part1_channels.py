"""Part 1 - channels.py"""

import pytest

from flight_controller.channels import (
    apply_deadband,
    clamp,
    get_channel,
    normalize_stick,
    normalize_throttle,
    validate_frame,
)
from flight_controller.config import Channel


class TestValidateFrame:
    def test_centered_frame_is_valid(self):
        assert validate_frame([1500] * 10) is True

    def test_limits_are_inclusive(self):
        assert validate_frame([1000] * 5 + [2000] * 5) is True
        assert validate_frame([988] * 5 + [2012] * 5) is True

    @pytest.mark.parametrize(
        "frame",
        [
            [1500] * 9,
            [1500] * 11,
            [],
            [1500] * 9 + [987],
            [1500] * 9 + [2013],
            [1500] * 9 + [1500.0],
            [1500] * 9 + ["1500"],
            [1500] * 9 + [None],
        ],
    )
    def test_invalid_frames(self, frame):
        assert validate_frame(frame) is False

    def test_never_raises_on_garbage(self):
        assert validate_frame(None) is False


class TestGetChannel:
    FRAME = [1100, 1200, 1300, 1400, 1500, 1600, 1700, 1800, 1900, 2000]

    def test_first_and_last(self):
        assert get_channel(self.FRAME, 1) == 1100
        assert get_channel(self.FRAME, 10) == 2000

    def test_accepts_channel_enum(self):
        assert get_channel(self.FRAME, Channel.THROTTLE) == 1300

    @pytest.mark.parametrize("bad", [0, 11, -1])
    def test_out_of_range_raises(self, bad):
        with pytest.raises(ValueError):
            get_channel(self.FRAME, bad)


class TestClamp:
    def test_inside(self):
        assert clamp(1500, 1000, 2000) == 1500

    def test_below_and_above(self):
        assert clamp(900, 1000, 2000) == 1000
        assert clamp(2150, 1000, 2000) == 2000

    def test_floats(self):
        assert clamp(-1.5, -1.0, 1.0) == -1.0


class TestDeadband:
    @pytest.mark.parametrize("value", [1480, 1490, 1500, 1512, 1520])
    def test_inside_band_snaps_to_center(self, value):
        assert apply_deadband(value) == 1500

    @pytest.mark.parametrize("value", [1000, 1479, 1521, 2000])
    def test_outside_band_unchanged(self, value):
        assert apply_deadband(value) == value

    def test_returns_int(self):
        assert isinstance(apply_deadband(1505), int)


class TestNormalize:
    @pytest.mark.parametrize(
        "value, expected",
        [(1000, -1.0), (1250, -0.5), (1500, 0.0), (1750, 0.5), (2000, 1.0)],
    )
    def test_stick(self, value, expected):
        assert normalize_stick(value) == pytest.approx(expected)

    def test_stick_clamps(self):
        assert normalize_stick(2012) == pytest.approx(1.0)
        assert normalize_stick(988) == pytest.approx(-1.0)

    @pytest.mark.parametrize(
        "value, expected", [(1000, 0.0), (1250, 0.25), (1500, 0.5), (2000, 1.0)]
    )
    def test_throttle(self, value, expected):
        assert normalize_throttle(value) == pytest.approx(expected)

    def test_throttle_clamps(self):
        assert normalize_throttle(988) == pytest.approx(0.0)
        assert normalize_throttle(2012) == pytest.approx(1.0)
