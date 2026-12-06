"""Part 4 - controller.py"""

import pytest

from flight_controller.controller import (
    FlightController,
    FlightMode,
    Setpoints,
    is_button_pressed,
    is_rising_edge,
)
from tests.conftest import build_frame

HIGH = 2000


def armed_controller() -> FlightController:
    fc = FlightController()
    fc.update(build_frame())
    fc.update(build_frame(ARM=HIGH))
    fc.update(build_frame())
    assert fc.armed, "Controller should arm with throttle low and ARM pressed"
    return fc


class TestButtons:
    def test_is_button_pressed(self):
        assert is_button_pressed(2000) is True
        assert is_button_pressed(1501) is True
        assert is_button_pressed(1500) is False
        assert is_button_pressed(1000) is False

    def test_rising_edge(self):
        assert is_rising_edge(1000, 2000) is True
        assert is_rising_edge(2000, 2000) is False
        assert is_rising_edge(2000, 1000) is False
        assert is_rising_edge(1000, 1000) is False


class TestArming:
    def test_starts_disarmed(self):
        fc = FlightController()
        assert fc.armed is False
        assert fc.mode is FlightMode.STABILIZE

    def test_can_arm_conditions(self):
        fc = FlightController()
        assert fc.can_arm(build_frame()) is True
        assert fc.can_arm(build_frame(THROTTLE=1050)) is True
        assert fc.can_arm(build_frame(THROTTLE=1051)) is False
        assert fc.can_arm(build_frame(EMERGENCY_STOP=HIGH)) is False
        assert fc.can_arm(build_frame(LINK_STATUS=HIGH)) is False

    def test_arm_then_disarm(self):
        fc = armed_controller()
        fc.process_buttons(build_frame(ARM=HIGH))
        assert fc.armed is False

    def test_holding_arm_toggles_only_once(self):
        fc = FlightController()
        fc.process_buttons(build_frame())
        for _ in range(10):
            fc.process_buttons(build_frame(ARM=HIGH))
        assert fc.armed is True

    def test_button_held_at_power_on_does_nothing(self):
        fc = FlightController()
        fc.process_buttons(build_frame(ARM=HIGH))
        assert fc.armed is False

    def test_will_not_arm_with_throttle_up(self):
        fc = FlightController()
        fc.process_buttons(build_frame(THROTTLE=1600))
        fc.process_buttons(build_frame(THROTTLE=1600, ARM=HIGH))
        assert fc.armed is False

    def test_emergency_stop_disarms(self):
        fc = armed_controller()
        fc.process_buttons(build_frame(THROTTLE=1700, EMERGENCY_STOP=HIGH))
        assert fc.armed is False


class TestModesAndToggles:
    def test_mode_cycles_and_wraps(self):
        fc = FlightController()
        fc.process_buttons(build_frame())
        seen = []
        for _ in range(4):
            fc.process_buttons(build_frame(MODE=HIGH))
            fc.process_buttons(build_frame())
            seen.append(fc.mode)
        assert seen == [
            FlightMode.ALTITUDE_HOLD,
            FlightMode.POSITION_HOLD,
            FlightMode.STABILIZE,
            FlightMode.ALTITUDE_HOLD,
        ]

    def test_wind_toggle(self):
        fc = FlightController()
        fc.process_buttons(build_frame())
        fc.process_buttons(build_frame(WIND_COMP=HIGH))
        assert fc.wind_compensation is True
        fc.process_buttons(build_frame())
        fc.process_buttons(build_frame(WIND_COMP=HIGH))
        assert fc.wind_compensation is False

    def test_link_status_sets_failsafe(self):
        fc = FlightController()
        fc.process_buttons(build_frame(LINK_STATUS=HIGH))
        assert fc.failsafe_active is True
        fc.process_buttons(build_frame())
        assert fc.failsafe_active is False


class TestSetpoints:
    def test_centered_sticks(self):
        sp = FlightController().compute_setpoints(build_frame())
        assert isinstance(sp, Setpoints)
        assert sp.roll_deg == pytest.approx(0.0)
        assert sp.pitch_deg == pytest.approx(0.0)
        assert sp.yaw_rate_dps == pytest.approx(0.0)
        assert sp.throttle == pytest.approx(0.0)
        assert sp.gimbal_deg == pytest.approx(-45.0)

    def test_full_sticks(self):
        frame = build_frame(ROLL=2000, PITCH=1000, THROTTLE=2000, YAW=1750, GIMBAL_TILT=2000)
        sp = FlightController().compute_setpoints(frame)
        assert sp.roll_deg == pytest.approx(30.0)
        assert sp.pitch_deg == pytest.approx(-30.0)
        assert sp.throttle == pytest.approx(1.0)
        assert sp.yaw_rate_dps == pytest.approx(90.0)
        assert sp.gimbal_deg == pytest.approx(0.0)

    def test_deadband_applied(self):
        sp = FlightController().compute_setpoints(build_frame(ROLL=1515, YAW=1485))
        assert sp.roll_deg == pytest.approx(0.0)
        assert sp.yaw_rate_dps == pytest.approx(0.0)


class TestUpdate:
    def test_disarmed_motors_off(self):
        fc = FlightController()
        assert fc.update(build_frame(THROTTLE=1800)) == [1000, 1000, 1000, 1000]

    def test_armed_idle(self):
        fc = armed_controller()
        assert fc.update(build_frame()) == [1080, 1080, 1080, 1080]

    def test_armed_throttle(self):
        fc = armed_controller()
        assert fc.update(build_frame(THROTTLE=1600)) == [1600, 1600, 1600, 1600]

    def test_roll_right(self):
        fc = armed_controller()
        # Half right stick -> roll command 0.5 * 0.20 = 0.10 -> 100 us
        assert fc.update(build_frame(THROTTLE=1500, ROLL=1750)) == [1600, 1400, 1400, 1600]

    def test_pitch_forward(self):
        fc = armed_controller()
        assert fc.update(build_frame(THROTTLE=1500, PITCH=1750)) == [1400, 1400, 1600, 1600]

    def test_yaw_right(self):
        fc = armed_controller()
        # Full right yaw -> 1.0 * 0.15 = 0.15 -> 150 us
        assert fc.update(build_frame(THROTTLE=1500, YAW=2000)) == [1350, 1650, 1350, 1650]

    def test_outputs_are_ints(self):
        fc = armed_controller()
        outputs = fc.update(build_frame(THROTTLE=1537, ROLL=1611, YAW=1433))
        assert len(outputs) == 4
        assert all(isinstance(m, int) for m in outputs)

    def test_failsafe_when_armed(self):
        fc = armed_controller()
        outputs = fc.update(build_frame(THROTTLE=1800, LINK_STATUS=2000))
        # 0.90 * hover(0.4204) = 0.3784 -> 1378
        assert outputs == [1378, 1378, 1378, 1378]
        assert fc.armed is True

    def test_invalid_frame_triggers_failsafe(self):
        fc = armed_controller()
        outputs = fc.update([1500] * 9)
        assert fc.failsafe_active is True
        assert outputs == [1378, 1378, 1378, 1378]

    def test_invalid_frame_disarmed_stays_off(self):
        fc = FlightController()
        assert fc.update([5000] * 10) == [1000, 1000, 1000, 1000]

    def test_emergency_stop_cuts_motors(self):
        fc = armed_controller()
        assert fc.update(build_frame(THROTTLE=1800, EMERGENCY_STOP=HIGH)) == [1000] * 4
