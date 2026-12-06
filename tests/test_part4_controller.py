"""Part 4 - controller.py"""

import pytest

from flight_controller.controller import (
    FlightController,
    FlightMode,
    RateProfile,
    Setpoints,
    is_rising_edge,
    is_switch_on,
    switch_position,
)
from tests.conftest import HIGH, LOW, MID, build_frame


def flying(**channels: int) -> list[int]:
    """A frame with the SE arm switch ON."""
    return build_frame(ARM=HIGH, **channels)


def armed_controller() -> FlightController:
    fc = FlightController()
    fc.update(build_frame())
    fc.update(flying())
    assert fc.armed, "Controller should arm when SE turns ON with throttle low"
    return fc


class TestSwitchHelpers:
    def test_is_switch_on(self):
        assert is_switch_on(2012) is True
        assert is_switch_on(1501) is True
        assert is_switch_on(1500) is False
        assert is_switch_on(988) is False

    @pytest.mark.parametrize(
        "value, position",
        [(988, 0), (1299, 0), (1300, 1), (1500, 1), (1700, 1), (1701, 2), (2012, 2)],
    )
    def test_switch_position(self, value, position):
        assert switch_position(value) == position

    def test_rising_edge(self):
        assert is_rising_edge(988, 2012) is True
        assert is_rising_edge(2012, 2012) is False
        assert is_rising_edge(2012, 988) is False
        assert is_rising_edge(988, 988) is False


class TestArming:
    def test_starts_disarmed(self):
        fc = FlightController()
        assert fc.armed is False
        assert fc.mode is FlightMode.STABILIZE
        assert fc.rate_profile is RateProfile.NORMAL

    def test_can_arm_conditions(self):
        fc = FlightController()
        assert fc.can_arm(build_frame()) is True
        assert fc.can_arm(build_frame(THROTTLE=1050)) is True
        assert fc.can_arm(build_frame(THROTTLE=1051)) is False
        assert fc.can_arm(build_frame(EMERGENCY_STOP=HIGH)) is False

    def test_se_on_arms_and_off_disarms(self):
        fc = FlightController()
        fc.process_switches(build_frame())
        fc.process_switches(flying())
        assert fc.armed is True
        fc.process_switches(build_frame())
        assert fc.armed is False

    def test_stays_armed_while_se_on(self):
        fc = FlightController()
        fc.process_switches(build_frame())
        fc.process_switches(flying())
        for _ in range(10):
            fc.process_switches(flying(THROTTLE=1600))
        assert fc.armed is True

    def test_se_on_at_power_on_does_not_arm(self):
        fc = FlightController()
        for _ in range(5):
            fc.process_switches(flying())
        assert fc.armed is False

    def test_will_not_arm_with_throttle_up(self):
        fc = FlightController()
        fc.process_switches(build_frame(THROTTLE=1600))
        fc.process_switches(flying(THROTTLE=1600))
        assert fc.armed is False
        # Lowering the throttle is not enough: SE must be flipped again.
        fc.process_switches(flying())
        assert fc.armed is False
        fc.process_switches(build_frame())
        fc.process_switches(flying())
        assert fc.armed is True

    def test_emergency_stop_disarms_until_se_is_cycled(self):
        fc = armed_controller()
        fc.process_switches(flying(THROTTLE=1700, EMERGENCY_STOP=HIGH))
        assert fc.armed is False
        fc.process_switches(flying())
        assert fc.armed is False
        fc.process_switches(build_frame())
        fc.process_switches(flying())
        assert fc.armed is True


class TestModeRatesAndWind:
    @pytest.mark.parametrize(
        "value, mode",
        [(LOW, FlightMode.STABILIZE), (MID, FlightMode.ALTITUDE_HOLD), (HIGH, FlightMode.POSITION_HOLD)],
    )
    def test_sb_selects_flight_mode(self, value, mode):
        fc = FlightController()
        fc.process_switches(build_frame(FLIGHT_MODE=value))
        assert fc.mode is mode

    @pytest.mark.parametrize(
        "value, profile",
        [(LOW, RateProfile.SMOOTH), (MID, RateProfile.NORMAL), (HIGH, RateProfile.SPORT)],
    )
    def test_sc_selects_rate_profile(self, value, profile):
        fc = FlightController()
        fc.process_switches(build_frame(RATE_PROFILE=value))
        assert fc.rate_profile is profile

    def test_sa_toggles_wind_compensation(self):
        fc = FlightController()
        fc.process_switches(build_frame())
        fc.process_switches(build_frame(WIND_COMP=HIGH))
        assert fc.wind_compensation is True
        fc.process_switches(build_frame(WIND_COMP=HIGH))
        assert fc.wind_compensation is True, "Holding SA must not toggle again"
        fc.process_switches(build_frame())
        fc.process_switches(build_frame(WIND_COMP=HIGH))
        assert fc.wind_compensation is False


class TestSetpoints:
    def test_centered_sticks(self):
        sp = FlightController().compute_setpoints(build_frame())
        assert isinstance(sp, Setpoints)
        assert sp.roll_deg == pytest.approx(0.0)
        assert sp.pitch_deg == pytest.approx(0.0)
        assert sp.yaw_rate_dps == pytest.approx(0.0)
        assert sp.throttle == pytest.approx(0.0)
        assert sp.camera_tilt_deg == pytest.approx(-45.0)

    def test_full_sticks_normal_profile(self):
        frame = build_frame(ROLL=HIGH, PITCH=LOW, THROTTLE=HIGH, YAW=1750, CAMERA_TILT=HIGH)
        sp = FlightController().compute_setpoints(frame)
        assert sp.roll_deg == pytest.approx(30.0)
        assert sp.pitch_deg == pytest.approx(-30.0)
        assert sp.throttle == pytest.approx(1.0)
        assert sp.yaw_rate_dps == pytest.approx(90.0)
        assert sp.camera_tilt_deg == pytest.approx(0.0)

    @pytest.mark.parametrize(
        "profile, tilt, yaw",
        [(RateProfile.SMOOTH, 15.0, 90.0), (RateProfile.NORMAL, 30.0, 180.0), (RateProfile.SPORT, 45.0, 270.0)],
    )
    def test_rate_profiles(self, profile, tilt, yaw):
        fc = FlightController()
        fc.rate_profile = profile
        sp = fc.compute_setpoints(build_frame(ROLL=2000, YAW=2000))
        assert sp.roll_deg == pytest.approx(tilt)
        assert sp.yaw_rate_dps == pytest.approx(yaw)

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
        assert fc.update(flying()) == [1080, 1080, 1080, 1080]

    def test_armed_throttle(self):
        fc = armed_controller()
        assert fc.update(flying(THROTTLE=1600)) == [1600, 1600, 1600, 1600]

    def test_roll_right(self):
        fc = armed_controller()
        # Half right stick -> roll command 0.5 * 0.20 = 0.10 -> 100 us
        assert fc.update(flying(THROTTLE=1500, ROLL=1750)) == [1600, 1400, 1400, 1600]

    def test_pitch_forward(self):
        fc = armed_controller()
        assert fc.update(flying(THROTTLE=1500, PITCH=1750)) == [1400, 1400, 1600, 1600]

    def test_yaw_right(self):
        fc = armed_controller()
        # Full right yaw -> 1.0 * 0.15 = 0.15 -> 150 us
        assert fc.update(flying(THROTTLE=1500, YAW=2000)) == [1350, 1650, 1350, 1650]

    def test_sport_profile_is_stronger(self):
        fc = armed_controller()
        # SPORT: half stick = 22.5 deg -> 22.5 / 30 * 0.20 = 0.15 -> 150 us
        frame = flying(THROTTLE=1500, ROLL=1750, RATE_PROFILE=HIGH)
        assert fc.update(frame) == [1650, 1350, 1350, 1650]

    def test_outputs_are_ints(self):
        fc = armed_controller()
        outputs = fc.update(flying(THROTTLE=1537, ROLL=1611, YAW=1433))
        assert len(outputs) == 4
        assert all(isinstance(m, int) for m in outputs)

    def test_link_lost_when_armed(self):
        fc = armed_controller()
        outputs = fc.update(None)
        # 0.90 * hover(0.4204) = 0.3784 -> 1378
        assert outputs == [1378, 1378, 1378, 1378]
        assert fc.failsafe_active is True
        assert fc.armed is True

    def test_link_recovers(self):
        fc = armed_controller()
        fc.update(None)
        assert fc.update(flying(THROTTLE=1600)) == [1600, 1600, 1600, 1600]
        assert fc.failsafe_active is False

    def test_invalid_frame_triggers_failsafe(self):
        fc = armed_controller()
        outputs = fc.update([1500] * 9)
        assert fc.failsafe_active is True
        assert outputs == [1378, 1378, 1378, 1378]

    def test_link_lost_when_disarmed_stays_off(self):
        fc = FlightController()
        assert fc.update(None) == [1000, 1000, 1000, 1000]

    def test_emergency_stop_cuts_motors(self):
        fc = armed_controller()
        assert fc.update(flying(THROTTLE=1800, EMERGENCY_STOP=HIGH)) == [1000] * 4
