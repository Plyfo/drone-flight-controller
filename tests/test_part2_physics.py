"""Part 2 - physics.py"""

import math

import pytest

from flight_controller.physics import (
    horizontal_acceleration,
    hover_throttle,
    mph_to_mps,
    net_vertical_acceleration,
    dial_to_camera_tilt_deg,
    stick_to_tilt_deg,
    stick_to_yaw_rate,
    thrust_for_level_flight,
    update_altitude,
    weight_newtons,
)


def test_mph_to_mps():
    assert mph_to_mps(4.0) == pytest.approx(1.78816)
    assert mph_to_mps(0.0) == 0.0


def test_weight():
    assert weight_newtons(1.2) == pytest.approx(11.772)
    assert weight_newtons(2.0, g=1.62) == pytest.approx(3.24)  # on the Moon


class TestHoverThrottle:
    def test_default_drone(self):
        assert hover_throttle(1.2, 28.0) == pytest.approx(0.42043, abs=1e-4)

    def test_exactly_full_power(self):
        assert hover_throttle(1.0, 9.81) == pytest.approx(1.0)

    def test_too_heavy_raises(self):
        with pytest.raises(ValueError):
            hover_throttle(5.0, 28.0)


def test_stick_to_tilt():
    assert stick_to_tilt_deg(0.5) == pytest.approx(15.0)
    assert stick_to_tilt_deg(-1.0) == pytest.approx(-30.0)
    assert stick_to_tilt_deg(1.0, max_tilt_deg=45.0) == pytest.approx(45.0)


def test_stick_to_yaw_rate():
    assert stick_to_yaw_rate(-1.0) == pytest.approx(-180.0)
    assert stick_to_yaw_rate(0.25) == pytest.approx(45.0)


@pytest.mark.parametrize(
    "stick, expected", [(-1.0, -90.0), (0.0, -45.0), (1.0, 0.0), (0.5, -22.5)]
)
def test_dial_to_camera_tilt(stick, expected):
    assert dial_to_camera_tilt_deg(stick) == pytest.approx(expected)


def test_horizontal_acceleration():
    assert horizontal_acceleration(0.0) == pytest.approx(0.0)
    assert horizontal_acceleration(30.0) == pytest.approx(5.6638, abs=1e-3)
    assert horizontal_acceleration(45.0) == pytest.approx(9.81)


def test_thrust_for_level_flight():
    assert thrust_for_level_flight(1.2, 0.0) == pytest.approx(11.772)
    assert thrust_for_level_flight(1.2, 30.0) == pytest.approx(13.593, abs=1e-3)


class TestNetVerticalAcceleration:
    def test_hover_is_zero(self):
        assert net_vertical_acceleration(11.772, 1.2) == pytest.approx(0.0)

    def test_climb(self):
        assert net_vertical_acceleration(14.0, 1.2) == pytest.approx(1.8567, abs=1e-3)

    def test_tilt_loses_lift(self):
        a = net_vertical_acceleration(11.772, 1.2, tilt_deg=30.0)
        assert a == pytest.approx((11.772 * math.cos(math.radians(30)) - 11.772) / 1.2)
        assert a < 0


class TestUpdateAltitude:
    def test_free_fall_one_second(self):
        y, v = update_altitude(10.0, 0.0, -9.81, 1.0)
        assert y == pytest.approx(5.095)
        assert v == pytest.approx(-9.81)

    def test_constant_velocity(self):
        y, v = update_altitude(0.0, 2.0, 0.0, 0.02)
        assert y == pytest.approx(0.04)
        assert v == pytest.approx(2.0)
