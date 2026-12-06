"""Bonus B - wind.py"""

import math

import pytest

from flight_controller.wind import (
    DENVER_EXAMPLE,
    WindReport,
    air_density,
    compass_to_degrees,
    compensation_tilt_deg,
    drag_force,
    tilt_to_channel_offset,
    wind_trim_offsets,
    wind_velocity_vector,
    world_to_body,
)


@pytest.mark.parametrize(
    "point, expected",
    [("N", 0.0), ("NNE", 22.5), ("E", 90.0), ("sw", 225.0), ("NNW", 337.5), (370, 10.0)],
)
def test_compass_to_degrees(point, expected):
    assert compass_to_degrees(point) == pytest.approx(expected)


def test_compass_invalid():
    with pytest.raises(ValueError):
        compass_to_degrees("NORTHISH")


@pytest.mark.parametrize(
    "from_deg, east, north",
    [(0.0, 0.0, -2.0), (90.0, -2.0, 0.0), (180.0, 0.0, 2.0), (270.0, 2.0, 0.0)],
)
def test_wind_velocity_vector(from_deg, east, north):
    e, n = wind_velocity_vector(2.0, from_deg)
    assert e == pytest.approx(east, abs=1e-9)
    assert n == pytest.approx(north, abs=1e-9)


def test_air_density():
    assert air_density(0.0) == pytest.approx(1.225)
    assert air_density(1609.0) == pytest.approx(1.0137, abs=1e-3)


def test_drag_force():
    assert drag_force(10.0, 1.225) == pytest.approx(2.45)
    assert drag_force(0.0, 1.225) == 0.0


def test_compensation_tilt():
    assert compensation_tilt_deg(0.0) == pytest.approx(0.0)
    assert compensation_tilt_deg(11.772) == pytest.approx(45.0)
    assert compensation_tilt_deg(-11.772) == pytest.approx(-45.0)


@pytest.mark.parametrize(
    "east, north, heading, fwd, right",
    [
        (0.0, 1.0, 0.0, 1.0, 0.0),
        (0.0, 1.0, 90.0, 0.0, -1.0),
        (0.0, 1.0, 180.0, -1.0, 0.0),
        (1.0, 0.0, 0.0, 0.0, 1.0),
        (1.0, 0.0, 90.0, 1.0, 0.0),
    ],
)
def test_world_to_body(east, north, heading, fwd, right):
    f, r = world_to_body(east, north, heading)
    assert f == pytest.approx(fwd, abs=1e-9)
    assert r == pytest.approx(right, abs=1e-9)


def test_tilt_to_channel_offset():
    assert tilt_to_channel_offset(15.0) == 250
    assert tilt_to_channel_offset(-30.0) == -500
    assert tilt_to_channel_offset(60.0) == 500
    assert isinstance(tilt_to_channel_offset(1.0), int)


class TestDenver:
    def test_facing_north_leans_forward(self):
        assert wind_trim_offsets(DENVER_EXAMPLE, 0.0) == (0, 5)

    def test_facing_south_leans_back(self):
        assert wind_trim_offsets(DENVER_EXAMPLE, 180.0) == (0, -5)

    def test_facing_east_leans_left(self):
        assert wind_trim_offsets(DENVER_EXAMPLE, 90.0) == (-5, 0)

    def test_strong_wind(self):
        storm = WindReport("Denver, CO", 20.0, "N", 1609.0)
        roll, pitch = wind_trim_offsets(storm, 0.0)
        assert roll == 0
        assert pitch == pytest.approx(131, abs=1)

    def test_diagonal_wind_splits_between_axes(self):
        report = WindReport("Test", 30.0, "NE", 0.0)
        roll, pitch = wind_trim_offsets(report, 0.0)
        assert roll > 0 and pitch > 0
        assert roll == pitch

    def test_calm_wind(self):
        calm = WindReport("Test", 0.0, "W", 0.0)
        assert wind_trim_offsets(calm, 45.0) == (0, 0)
