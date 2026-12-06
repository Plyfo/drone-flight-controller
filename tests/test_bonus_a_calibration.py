"""Bonus A - calibration.py"""

import pytest

from flight_controller.calibration import (
    apply_expo,
    apply_trim,
    compute_trim,
    hover_centered_throttle,
    map_endpoints,
    measure_center,
    rescale_deadband,
    tilt_compensated_throttle,
)


def test_measure_center():
    assert measure_center([1503, 1505, 1504, 1506]) == 1504
    assert measure_center([1500]) == 1500
    with pytest.raises(ValueError):
        measure_center([])


def test_trim_round_trip():
    trim = compute_trim(1504)
    assert trim == -4
    assert apply_trim(1504, trim) == 1500
    assert compute_trim(1492) == 8


def test_apply_trim_clamps():
    assert apply_trim(1995, 10) == 2000
    assert apply_trim(1003, -10) == 1000


@pytest.mark.parametrize(
    "value, expected",
    [(1020, 1000), (1980, 2000), (1500, 1500), (1740, 1750), (1000, 1000), (2010, 2000)],
)
def test_map_endpoints(value, expected):
    result = map_endpoints(value, 1020, 1980)
    assert result == expected
    assert isinstance(result, int)


class TestRescaleDeadband:
    def test_inside_band(self):
        assert rescale_deadband(1520) == 0.0
        assert rescale_deadband(1480) == 0.0

    def test_full_stick(self):
        assert rescale_deadband(2000) == pytest.approx(1.0)
        assert rescale_deadband(1000) == pytest.approx(-1.0)

    def test_no_jump_at_edge(self):
        assert rescale_deadband(1521) == pytest.approx(1 / 480)

    def test_midpoint(self):
        assert rescale_deadband(1760) == pytest.approx(0.5)


class TestExpo:
    def test_endpoints_unchanged(self):
        for expo in (0.0, 0.3, 1.0):
            assert apply_expo(1.0, expo) == pytest.approx(1.0)
            assert apply_expo(-1.0, expo) == pytest.approx(-1.0)
            assert apply_expo(0.0, expo) == pytest.approx(0.0)

    def test_softens_center(self):
        assert apply_expo(0.5, 0.3) == pytest.approx(0.3875)
        assert abs(apply_expo(0.2, 0.5)) < 0.2

    def test_invalid_expo(self):
        with pytest.raises(ValueError):
            apply_expo(0.5, 1.5)


@pytest.mark.parametrize(
    "stick, expected", [(0.0, 0.0), (0.25, 0.21), (0.5, 0.42), (0.75, 0.71), (1.0, 1.0)]
)
def test_hover_centered_throttle(stick, expected):
    assert hover_centered_throttle(stick, 0.42) == pytest.approx(expected)


def test_tilt_compensated_throttle():
    assert tilt_compensated_throttle(0.42, 0.0, 0.0) == pytest.approx(0.42)
    assert tilt_compensated_throttle(0.42, 30.0, 0.0) == pytest.approx(0.48497, abs=1e-4)
    assert tilt_compensated_throttle(0.42, 0.0, -30.0) == pytest.approx(0.48497, abs=1e-4)
    assert tilt_compensated_throttle(0.95, 30.0, 30.0) == pytest.approx(1.0)
