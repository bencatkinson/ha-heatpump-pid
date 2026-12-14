"""Effort strategy against a model of the office unit (tests/office_plant.py)."""

import statistics

from custom_components.heatpump_pid.climate import build_params
from custom_components.heatpump_pid.const import DEFAULTS
from custom_components.heatpump_pid.controller import Learned
from custom_components.heatpump_pid.effort import MAX_SP_ABOVE_HOLD, EffortController

from .office_plant import OfficeUnit, simulate


def _learned() -> Learned:
    """What the real controller had learned by mid-December 2026, including a
    max power taken from an 800 W spike the unit never sustains."""
    lr = Learned(max_power=800.0, max_hz=90.0)
    lr.heat.min_effort = 0.313
    lr.heat.hold_setpoint = 24.94
    lr.heat.stop_setpoint = 24.99
    lr.heat.start_offset = 2.5
    return lr


def _run(outdoor: float, hours: float = 48):
    ctrl = EffortController(build_params(DEFAULTS), _learned())
    unit = OfficeUnit(outdoor=outdoor)
    temps, reasons = simulate(ctrl, unit, 22.5, hours)
    return ctrl, unit, temps[12 * 60 :], reasons[12 * 60 :]


def test_holds_target_without_cycling_in_cold_weather():
    # 230 W is a little short here and 450 W too much: it used to wind the
    # setpoint up to 31, overshoot to 23.1 and hard-off every few hours.
    for outdoor in (0.0, 5.0):
        _, unit, temps, reasons = _run(outdoor)
        assert abs(statistics.mean(temps) - 22.5) < 0.15
        assert max(temps) - min(temps) < 0.4
        assert "too_warm" not in reasons
        assert unit.starts <= 1


def test_setpoint_capped_once_unit_has_stepped_up():
    ctrl, unit, _, _ = _run(0.0, hours=6)
    hold = ctrl.learned.heat.hold_setpoint
    for row in ctrl.history:
        if row["effort"] is not None and row["effort"] > ctrl.learned.heat.min_effort + 0.12:
            assert row["sp"] <= hold + MAX_SP_ABOVE_HOLD + 1e-6


def test_mild_weather_overshoot_is_bounded():
    # 230 W is more than the room needs at 10 °C: it has to cycle, but long runs.
    _, unit, temps, _ = _run(10.0)
    assert max(temps) < 23.2
    assert unit.starts <= 6
