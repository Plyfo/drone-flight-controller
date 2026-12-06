"""Part 3 - mixer.py"""

import pytest

from flight_controller.mixer import mix_quad_x, motor_to_pwm


def test_pure_throttle_is_equal():
    assert mix_quad_x(0.5, 0.0, 0.0, 0.0) == pytest.approx((0.5, 0.5, 0.5, 0.5))


def test_roll_right_raises_left_motors():
    m1, m2, m3, m4 = mix_quad_x(0.5, 0.1, 0.0, 0.0)
    assert (m1, m4) == pytest.approx((0.6, 0.6))
    assert (m2, m3) == pytest.approx((0.4, 0.4))


def test_pitch_forward_raises_rear_motors():
    m1, m2, m3, m4 = mix_quad_x(0.5, 0.0, 0.1, 0.0)
    assert (m3, m4) == pytest.approx((0.6, 0.6))
    assert (m1, m2) == pytest.approx((0.4, 0.4))


def test_yaw_clockwise_raises_ccw_motors():
    m1, m2, m3, m4 = mix_quad_x(0.5, 0.0, 0.0, 0.1)
    assert (m2, m4) == pytest.approx((0.6, 0.6))
    assert (m1, m3) == pytest.approx((0.4, 0.4))


def test_outputs_are_clamped():
    result = mix_quad_x(0.95, 0.2, 0.2, 0.15)
    assert all(0.0 <= m <= 1.0 for m in result)
    assert result[3] == pytest.approx(1.0)
    result = mix_quad_x(0.05, -0.2, 0.0, 0.0)
    assert result[0] == pytest.approx(0.0)


def test_returns_tuple_of_four():
    result = mix_quad_x(0.3, 0.0, 0.0, 0.0)
    assert isinstance(result, tuple) and len(result) == 4


@pytest.mark.parametrize(
    "command, expected",
    [(0.0, 1000), (0.42, 1420), (1.0, 2000), (0.4567, 1457), (-0.2, 1000), (1.3, 2000)],
)
def test_motor_to_pwm(command, expected):
    result = motor_to_pwm(command)
    assert result == expected
    assert isinstance(result, int)
