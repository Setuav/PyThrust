import json
import math
from pathlib import Path

import pytest

from pythrust.battery import (
    BatteryIntegrationResult,
    BatteryState,
    FixedVoltageBattery,
    RateMapBattery,
)


PROJECT_ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture
def rate_map_battery():
    return RateMapBattery(
        name="Example pack",
        capacity_ah=4.2,
        cutoff_voltage_v=2.5,
        charge_voltage_v=4.2,
        max_current_a=20.0,
        series=4,
        parallel=2,
        dod=[0.0, 0.5, 1.0],
        ocv_v=[4.2, 3.8, 3.2],
        resistance_ohm=[0.02, 0.03, 0.05],
    )


def test_fixed_voltage_battery_terminal_values():
    battery = FixedVoltageBattery(voltage_v=14.8, discharge_efficiency=0.95)

    assert battery.terminal_voltage(current_a=10.0) == 14.8
    assert math.isclose(battery.terminal_power(current_a=10.0), 14.8 * 10.0 / 0.95)


def test_battery_state_dod_round_trip():
    state = BatteryState.from_dod(0.25)

    assert state.soc == 0.75
    assert state.dod == 0.25


@pytest.mark.parametrize("soc", [math.nan, math.inf, -math.inf])
def test_battery_state_rejects_non_finite_soc(soc):
    with pytest.raises(ValueError, match="soc"):
        BatteryState(soc=soc)


@pytest.mark.parametrize("dod", [math.nan, math.inf, -math.inf])
def test_battery_state_rejects_non_finite_dod(dod):
    with pytest.raises(ValueError, match="dod"):
        BatteryState.from_dod(dod)


def test_battery_integration_result_normalizes_histories():
    final_state = BatteryState(soc=0.9)
    result = BatteryIntegrationResult(
        final_state=final_state,
        time_s=[0, 10],
        dod=[0.0, 0.1],
        voltage_v=[16.0, 15.8],
        current_a=[8.0, 8.0],
        c_rate=[1.0, 1.0],
        power_w=[128.0, 126.4],
        efficiency=[0.95, 0.94],
        delivered_energy_wh=0.35,
        consumed_charge_ah=0.022,
        is_feasible=True,
        stop_reason="duration_complete",
    )

    assert result.final_state is final_state
    assert result.time_s == (0.0, 10.0)
    assert result.dod == (0.0, 0.1)
    assert result.stop_reason == "duration_complete"


def test_battery_integration_result_rejects_mismatched_histories():
    with pytest.raises(ValueError, match="same length"):
        BatteryIntegrationResult(
            final_state=BatteryState(soc=0.9),
            time_s=[0.0, 10.0],
            dod=[0.0],
            voltage_v=[16.0, 15.8],
            current_a=[8.0, 8.0],
            c_rate=[1.0, 1.0],
            power_w=[128.0, 126.4],
            efficiency=[0.95, 0.94],
            delivered_energy_wh=0.35,
            consumed_charge_ah=0.022,
            is_feasible=True,
            stop_reason="duration_complete",
        )


def test_rate_map_state_at_current(rate_map_battery):
    state = BatteryState(soc=0.5)
    point = rate_map_battery.state_at_current(state=state, current_a=8.0)

    assert point.is_feasible is True
    assert math.isclose(point.cell_current_a, 4.0)
    assert math.isclose(point.cell_voltage_v, 3.8 - 0.03 * 4.0)
    assert math.isclose(point.terminal_voltage_v, (3.8 - 0.03 * 4.0) * 4)
    assert math.isclose(point.power_w, point.terminal_voltage_v * 8.0)
    assert math.isclose(point.c_rate, 4.0 / 4.2)


def test_rate_map_state_at_power(rate_map_battery):
    state = BatteryState(soc=0.5)
    point = rate_map_battery.state_at_power(state=state, power_w=100.0)

    ocv = 3.8
    resistance = 0.03
    cell_power = 100.0 / (4 * 2)
    expected_cell_current = (ocv - math.sqrt(ocv**2 - 4.0 * resistance * cell_power)) / (
        2.0 * resistance
    )

    assert point.is_feasible is True
    assert math.isclose(point.cell_current_a, expected_cell_current)
    assert math.isclose(point.power_w, 100.0, rel_tol=1e-12)


def test_rate_map_state_at_power_loss(rate_map_battery):
    state = BatteryState(soc=0.5)
    point = rate_map_battery.state_at_power_loss(state=state, power_loss_w=7.68)

    internal_loss_w = (
        point.cell_current_a**2
        * point.resistance_ohm
        * rate_map_battery.series
        * rate_map_battery.parallel
    )

    assert point.is_feasible is True
    assert math.isclose(internal_loss_w, 7.68)


@pytest.mark.parametrize("power_loss_w", [-1.0, math.nan])
def test_rate_map_state_at_power_loss_rejects_invalid_inputs(rate_map_battery, power_loss_w):
    with pytest.raises(ValueError, match="power_loss_w"):
        rate_map_battery.state_at_power_loss(state=BatteryState(soc=0.5), power_loss_w=power_loss_w)


def test_rate_map_reports_infeasible_power(rate_map_battery):
    state = BatteryState(soc=0.5)
    point = rate_map_battery.state_at_power(state=state, power_w=2000.0)

    assert point.is_feasible is False
    assert point.infeasible_reason == "power_limit"


def test_rate_map_preserves_first_infeasible_reason(rate_map_battery):
    state = BatteryState(soc=0.5)
    point = rate_map_battery.state_at_current(state=state, current_a=1000.0)

    assert point.is_feasible is False
    assert point.cell_current_a > rate_map_battery.max_current_a
    assert point.cell_voltage_v < rate_map_battery.cutoff_voltage_v
    assert point.infeasible_reason == "current_limit"


def test_rate_map_step_current(rate_map_battery):
    state = BatteryState(soc=1.0)
    next_state = rate_map_battery.step_current(state=state, current_a=8.4, dt_s=1800.0)

    assert math.isclose(next_state.dod, 0.5)
    assert math.isclose(next_state.soc, 0.5)


def test_rate_map_integrates_constant_current(rate_map_battery):
    result = rate_map_battery.integrate_current(
        state=BatteryState(soc=1.0),
        current_a=8.4,
        dt_s=1800.0,
        max_step_s=60.0,
    )

    expected_energy_wh = ((16.464 + 14.696) / 2.0) * 8.4 * 0.5

    assert result.is_feasible is True
    assert result.stop_reason == "duration_complete"
    assert math.isclose(result.final_state.dod, 0.5)
    assert math.isclose(result.consumed_charge_ah, 4.2)
    assert math.isclose(result.delivered_energy_wh, expected_energy_wh)
    assert result.time_s[0] == 0.0
    assert result.time_s[-1] == 1800.0
    assert result.dod[-1] == result.final_state.dod


def test_rate_map_integrates_constant_c_rate_like_current(rate_map_battery):
    c_rate = rate_map_battery.integrate_c_rate(
        state=BatteryState(soc=1.0),
        c_rate=1.0,
        dt_s=600.0,
        max_step_s=60.0,
    )
    current = rate_map_battery.integrate_current(
        state=BatteryState(soc=1.0),
        current_a=rate_map_battery.rated_current_a * rate_map_battery.parallel,
        dt_s=600.0,
        max_step_s=60.0,
    )

    assert c_rate.final_state == current.final_state
    assert c_rate.delivered_energy_wh == current.delivered_energy_wh
    assert c_rate.consumed_charge_ah == current.consumed_charge_ah


def test_rate_map_integrates_zero_current_without_changing_state(rate_map_battery):
    result = rate_map_battery.integrate_current(
        state=BatteryState(soc=0.8),
        current_a=0.0,
        dt_s=120.0,
    )

    assert result.is_feasible is True
    assert result.stop_reason == "duration_complete"
    assert result.time_s == (0.0, 120.0)
    assert all(math.isclose(dod, 0.2) for dod in result.dod)
    assert result.consumed_charge_ah == 0.0
    assert result.delivered_energy_wh == 0.0


def test_rate_map_integrates_zero_duration_without_extra_sample(rate_map_battery):
    result = rate_map_battery.integrate_current(
        state=BatteryState(soc=0.8),
        current_a=8.0,
        dt_s=0.0,
    )

    assert result.is_feasible is True
    assert result.stop_reason == "duration_complete"
    assert result.time_s == (0.0,)
    assert math.isclose(result.dod[0], 0.2)


def test_rate_map_integrates_current_until_voltage_cutoff(rate_map_battery):
    result = rate_map_battery.integrate_current(
        state=BatteryState(soc=1.0),
        current_a=36.0,
        dt_s=1200.0,
        max_step_s=60.0,
    )

    assert result.is_feasible is False
    assert result.stop_reason == "voltage_cutoff"
    assert result.time_s[-1] < 1200.0
    assert math.isclose(result.voltage_v[-1] / rate_map_battery.series, rate_map_battery.cutoff_voltage_v)
    assert result.final_state.dod < 1.0


def test_rate_map_integrates_current_until_dod_limit(rate_map_battery):
    result = rate_map_battery.integrate_current(
        state=BatteryState(soc=1.0),
        current_a=1.0,
        dt_s=40000.0,
        max_step_s=5000.0,
    )

    assert result.is_feasible is False
    assert result.stop_reason == "dod_limit"
    assert result.final_state.dod == 1.0
    assert math.isclose(result.time_s[-1], 30240.0)
    assert math.isclose(result.consumed_charge_ah, 8.4)


def test_rate_map_integrates_current_reports_initial_infeasible_state(rate_map_battery):
    result = rate_map_battery.integrate_current(
        state=BatteryState(soc=0.5),
        current_a=1000.0,
        dt_s=60.0,
    )

    assert result.is_feasible is False
    assert result.stop_reason == "current_limit"
    assert result.time_s == (0.0,)
    assert result.consumed_charge_ah == 0.0
    assert result.delivered_energy_wh == 0.0


@pytest.mark.parametrize(
    ("kwargs", "message"),
    [
        ({"current_a": -1.0}, "current_a"),
        ({"current_a": math.nan}, "current_a"),
        ({"dt_s": -1.0}, "dt_s"),
        ({"dt_s": math.inf}, "dt_s"),
        ({"max_step_s": 0.0}, "max_step_s"),
        ({"max_step_s": math.nan}, "max_step_s"),
    ],
)
def test_rate_map_integrate_current_rejects_invalid_inputs(rate_map_battery, kwargs, message):
    params = {
        "state": BatteryState(soc=1.0),
        "current_a": 1.0,
        "dt_s": 10.0,
        "max_step_s": 1.0,
    }
    params.update(kwargs)

    with pytest.raises(ValueError, match=message):
        rate_map_battery.integrate_current(**params)


def test_rate_map_integrates_constant_power(rate_map_battery):
    result = rate_map_battery.integrate_power(
        state=BatteryState(soc=1.0),
        power_w=100.0,
        dt_s=600.0,
        max_step_s=10.0,
    )

    assert result.is_feasible is True
    assert result.stop_reason == "duration_complete"
    assert result.final_state.dod > 0.0
    assert result.time_s[0] == 0.0
    assert result.time_s[-1] == 600.0
    assert math.isclose(result.delivered_energy_wh, 100.0 * 600.0 / 3600.0)
    assert result.consumed_charge_ah > 0.0
    assert result.current_a[-1] > result.current_a[0]
    assert result.voltage_v[-1] < result.voltage_v[0]


def test_rate_map_integrates_zero_power_without_changing_state(rate_map_battery):
    result = rate_map_battery.integrate_power(
        state=BatteryState(soc=0.8),
        power_w=0.0,
        dt_s=120.0,
    )

    assert result.is_feasible is True
    assert result.stop_reason == "duration_complete"
    assert result.time_s == (0.0, 120.0)
    assert all(math.isclose(dod, 0.2) for dod in result.dod)
    assert result.consumed_charge_ah == 0.0
    assert result.delivered_energy_wh == 0.0


def test_rate_map_integrates_zero_power_duration_without_extra_sample(rate_map_battery):
    result = rate_map_battery.integrate_power(
        state=BatteryState(soc=0.8),
        power_w=100.0,
        dt_s=0.0,
    )

    assert result.is_feasible is True
    assert result.stop_reason == "duration_complete"
    assert result.time_s == (0.0,)
    assert math.isclose(result.dod[0], 0.2)


def test_rate_map_integrates_power_until_voltage_cutoff(rate_map_battery):
    result = rate_map_battery.integrate_power(
        state=BatteryState(soc=1.0),
        power_w=300.0,
        dt_s=20000.0,
        max_step_s=20.0,
    )

    assert result.is_feasible is False
    assert result.stop_reason == "voltage_cutoff"
    assert result.time_s[-1] < 20000.0
    assert math.isclose(result.voltage_v[-1] / rate_map_battery.series, rate_map_battery.cutoff_voltage_v)
    assert math.isclose(result.delivered_energy_wh, 300.0 * result.time_s[-1] / 3600.0)


def test_rate_map_integrates_power_until_dod_limit(rate_map_battery):
    result = rate_map_battery.integrate_power(
        state=BatteryState(soc=1.0),
        power_w=120.0,
        dt_s=20000.0,
        max_step_s=20.0,
    )

    assert result.is_feasible is False
    assert result.stop_reason == "dod_limit"
    assert result.final_state.dod == 1.0
    assert result.voltage_v[-1] / rate_map_battery.series > rate_map_battery.cutoff_voltage_v
    assert math.isclose(result.delivered_energy_wh, 120.0 * result.time_s[-1] / 3600.0)


def test_rate_map_integrates_power_reports_initial_power_limit(rate_map_battery):
    result = rate_map_battery.integrate_power(
        state=BatteryState(soc=0.5),
        power_w=2000.0,
        dt_s=60.0,
    )

    assert result.is_feasible is False
    assert result.stop_reason == "power_limit"
    assert result.time_s == (0.0,)
    assert result.consumed_charge_ah == 0.0
    assert result.delivered_energy_wh == 0.0


@pytest.mark.parametrize(
    ("kwargs", "message"),
    [
        ({"power_w": -1.0}, "power_w"),
        ({"power_w": math.nan}, "power_w"),
        ({"dt_s": -1.0}, "dt_s"),
        ({"dt_s": math.inf}, "dt_s"),
        ({"max_step_s": 0.0}, "max_step_s"),
        ({"max_step_s": math.nan}, "max_step_s"),
    ],
)
def test_rate_map_integrate_power_rejects_invalid_inputs(rate_map_battery, kwargs, message):
    params = {
        "state": BatteryState(soc=1.0),
        "power_w": 100.0,
        "dt_s": 10.0,
        "max_step_s": 1.0,
    }
    params.update(kwargs)

    with pytest.raises(ValueError, match=message):
        rate_map_battery.integrate_power(**params)


def test_rate_map_integrates_constant_voltage(rate_map_battery):
    result = rate_map_battery.integrate_voltage(
        state=BatteryState(soc=0.5),
        voltage_v=14.8,
        dt_s=120.0,
        max_step_s=10.0,
    )

    assert result.is_feasible is True
    assert result.stop_reason == "duration_complete"
    assert result.final_state.dod > 0.5
    assert all(math.isclose(voltage, 14.8) for voltage in result.voltage_v)


def test_rate_map_integrates_constant_load_resistance(rate_map_battery):
    result = rate_map_battery.integrate_load_resistance(
        state=BatteryState(soc=1.0),
        resistance_ohm=1.5,
        dt_s=120.0,
        max_step_s=10.0,
    )

    assert result.is_feasible is True
    assert result.stop_reason == "duration_complete"
    assert result.final_state.dod > 0.0
    assert result.current_a[-1] > 0.0
    assert math.isclose(result.power_w[-1], result.voltage_v[-1] * result.current_a[-1])


def test_rate_map_integrates_constant_power_loss(rate_map_battery):
    result = rate_map_battery.integrate_power_loss(
        state=BatteryState(soc=1.0),
        power_loss_w=4.0,
        dt_s=120.0,
        max_step_s=10.0,
    )

    point_loss_w = (
        (result.current_a[-1] / rate_map_battery.parallel) ** 2
        * rate_map_battery.resistance(result.final_state.dod)
        * rate_map_battery.series
        * rate_map_battery.parallel
    )

    assert result.is_feasible is True
    assert result.stop_reason == "duration_complete"
    assert result.final_state.dod > 0.0
    assert math.isclose(point_loss_w, 4.0)


@pytest.mark.parametrize(
    ("method_name", "kwargs", "message"),
    [
        ("integrate_voltage", {"voltage_v": -1.0, "dt_s": 10.0}, "voltage_v"),
        ("integrate_load_resistance", {"resistance_ohm": 0.0, "dt_s": 10.0}, "resistance_ohm"),
        ("integrate_power_loss", {"power_loss_w": math.nan, "dt_s": 10.0}, "power_loss_w"),
    ],
)
def test_rate_map_extended_integrators_reject_invalid_inputs(
    rate_map_battery,
    method_name,
    kwargs,
    message,
):
    method = getattr(rate_map_battery, method_name)

    with pytest.raises(ValueError, match=message):
        method(state=BatteryState(soc=1.0), **kwargs)


def test_rate_map_integrates_current_to_target_dod(rate_map_battery):
    result = rate_map_battery.integrate_current_to_dod(
        state=BatteryState(soc=1.0),
        current_a=8.4,
        dod_final=0.5,
        max_step_s=60.0,
    )

    assert result.is_feasible is True
    assert result.stop_reason == "dod_target"
    assert math.isclose(result.final_state.dod, 0.5)
    assert math.isclose(result.time_s[-1], 1800.0)
    assert math.isclose(result.consumed_charge_ah, 4.2)


def test_rate_map_integrates_power_to_target_dod(rate_map_battery):
    result = rate_map_battery.integrate_power_to_dod(
        state=BatteryState(soc=1.0),
        power_w=100.0,
        dod_final=0.3,
        max_step_s=10.0,
    )

    assert result.is_feasible is True
    assert result.stop_reason == "dod_target"
    assert math.isclose(result.final_state.dod, 0.3, abs_tol=1e-10)
    assert math.isclose(result.delivered_energy_wh, 100.0 * result.time_s[-1] / 3600.0)


@pytest.mark.parametrize("dod_final", [0.0, -0.1, 1.1, math.nan])
def test_rate_map_integrate_to_dod_rejects_invalid_target(rate_map_battery, dod_final):
    with pytest.raises(ValueError, match="dod_final"):
        rate_map_battery.integrate_current_to_dod(
            state=BatteryState(soc=1.0),
            current_a=8.4,
            dod_final=dod_final,
        )


def test_rate_map_solves_dod_at_voltage_power(rate_map_battery):
    state = BatteryState.from_dod(0.5)
    point = rate_map_battery.state_at_power(state=state, power_w=100.0)

    dod_from_voltage = rate_map_battery.dod_at_voltage_power(
        voltage_v=point.terminal_voltage_v,
        power_w=point.power_w,
    )
    dod_from_power = rate_map_battery.dod_at_power_voltage(
        power_w=point.power_w,
        voltage_v=point.terminal_voltage_v,
    )

    assert math.isclose(dod_from_voltage, 0.5, abs_tol=1e-10)
    assert math.isclose(dod_from_power, 0.5, abs_tol=1e-10)


def test_rate_map_integrates_power_profile(rate_map_battery):
    result = rate_map_battery.integrate_power_profile(
        state=BatteryState(soc=1.0),
        power_w=[100.0, 60.0],
        durations_s=[120.0, 180.0],
        max_step_s=10.0,
    )
    first = rate_map_battery.integrate_power(
        state=BatteryState(soc=1.0),
        power_w=100.0,
        dt_s=120.0,
        max_step_s=10.0,
    )
    second = rate_map_battery.integrate_power(
        state=first.final_state,
        power_w=60.0,
        dt_s=180.0,
        max_step_s=10.0,
    )

    assert result.is_feasible is True
    assert result.stop_reason == "duration_complete"
    assert math.isclose(result.time_s[-1], 300.0)
    assert result.final_state == second.final_state
    assert math.isclose(result.delivered_energy_wh, first.delivered_energy_wh + second.delivered_energy_wh)
    assert math.isclose(result.consumed_charge_ah, first.consumed_charge_ah + second.consumed_charge_ah)


def test_rate_map_integrate_power_profile_rejects_mismatched_segments(rate_map_battery):
    with pytest.raises(ValueError, match="same length"):
        rate_map_battery.integrate_power_profile(
            state=BatteryState(soc=1.0),
            power_w=[100.0, 60.0],
            durations_s=[120.0],
        )


def test_rate_map_dod_energy_knockdown(rate_map_battery):
    full = rate_map_battery.energy_knockdown_dod(0.0, 1.0)
    first_half = rate_map_battery.energy_knockdown_dod(0.0, 0.5)

    assert math.isclose(full, 1.0)
    assert math.isclose(first_half, 2.0 / 3.75)


@pytest.mark.parametrize(
    ("dod_initial", "dod_final"),
    [
        (-0.1, 0.5),
        (0.5, 1.1),
        (0.5, 0.5),
        (0.8, 0.2),
        (math.nan, 0.5),
    ],
)
def test_rate_map_dod_energy_knockdown_rejects_invalid_inputs(
    rate_map_battery,
    dod_initial,
    dod_final,
):
    with pytest.raises(ValueError, match="dod"):
        rate_map_battery.energy_knockdown_dod(dod_initial, dod_final)


def test_rate_map_c_rate_energy_knockdown(rate_map_battery):
    zero_c = rate_map_battery.energy_knockdown_c_rate(0.0)
    half_c = rate_map_battery.energy_knockdown_c_rate(0.5, max_step_s=60.0)
    one_c = rate_map_battery.energy_knockdown_c_rate(1.0, max_step_s=60.0)

    assert zero_c == 1.0
    assert 0.0 < one_c < half_c < zero_c


@pytest.mark.parametrize(
    ("kwargs", "message"),
    [
        ({"c_rate": -1.0}, "c_rate"),
        ({"c_rate": math.nan}, "c_rate"),
        ({"max_step_s": 0.0}, "max_step_s"),
        ({"max_step_s": math.inf}, "max_step_s"),
    ],
)
def test_rate_map_c_rate_energy_knockdown_rejects_invalid_inputs(
    rate_map_battery,
    kwargs,
    message,
):
    params = {"c_rate": 1.0, "max_step_s": 60.0}
    params.update(kwargs)

    with pytest.raises(ValueError, match=message):
        rate_map_battery.energy_knockdown_c_rate(**params)


def test_rate_map_reverse_current_integration_finds_start_state(rate_map_battery):
    result = rate_map_battery.integrate_current(
        state=BatteryState.from_dod(0.5),
        current_a=8.4,
        dt_s=900.0,
        max_step_s=10.0,
        reverse=True,
    )

    assert result.is_feasible is True
    assert result.stop_reason == "duration_complete"
    assert math.isclose(result.final_state.dod, 0.5)
    assert math.isclose(result.initial_state.dod, 0.25, abs_tol=1e-9)
    assert result.time_s[0] == 0.0
    assert math.isclose(result.time_s[-1], 900.0)
    assert all(b > a for a, b in zip(result.time_s, result.time_s[1:]))
    assert all(b > a for a, b in zip(result.dod, result.dod[1:]))
    assert math.isclose(result.consumed_charge_ah, 8.4 * 900.0 / 3600.0)


def test_rate_map_reverse_power_integration_matches_forward(rate_map_battery):
    end_state = BatteryState.from_dod(0.6)
    backward = rate_map_battery.integrate_power(
        state=end_state, power_w=200.0, dt_s=1200.0, max_step_s=5.0, reverse=True
    )
    forward = rate_map_battery.integrate_power(
        state=backward.initial_state, power_w=200.0, dt_s=1200.0, max_step_s=5.0
    )

    assert backward.is_feasible is True
    assert math.isclose(forward.final_state.dod, end_state.dod, abs_tol=1e-6)
    assert math.isclose(forward.delivered_energy_wh, backward.delivered_energy_wh, rel_tol=1e-6)


def test_rate_map_reverse_integration_stops_at_full_charge(rate_map_battery):
    result = rate_map_battery.integrate_current(
        state=BatteryState.from_dod(0.1),
        current_a=8.4,
        dt_s=900.0,
        max_step_s=10.0,
        reverse=True,
    )

    assert result.is_feasible is False
    assert result.stop_reason == "dod_limit"
    assert math.isclose(result.initial_state.dod, 0.0, abs_tol=1e-9)
    assert math.isclose(result.final_state.dod, 0.1)
    assert math.isclose(result.time_s[-1], 0.1 * 3600.0, rel_tol=1e-6)


def test_rate_map_reverse_power_profile_ends_at_given_state(rate_map_battery):
    end_state = BatteryState.from_dod(0.7)
    backward = rate_map_battery.integrate_power_profile(
        state=end_state,
        power_w=[250.0, 120.0],
        durations_s=[300.0, 600.0],
        max_step_s=5.0,
        reverse=True,
    )
    forward = rate_map_battery.integrate_power_profile(
        state=backward.initial_state,
        power_w=[250.0, 120.0],
        durations_s=[300.0, 600.0],
        max_step_s=5.0,
    )

    assert backward.is_feasible is True
    assert backward.final_state is end_state
    assert math.isclose(backward.time_s[-1], 900.0)
    assert all(b >= a for a, b in zip(backward.time_s, backward.time_s[1:]))
    assert math.isclose(forward.final_state.dod, end_state.dod, abs_tol=1e-6)
    assert math.isclose(backward.power_w[0], 250.0, rel_tol=1e-9)
    assert math.isclose(backward.power_w[-1], 120.0, rel_tol=1e-9)


def _aged(battery, *, resistance_factor=1.0, capacity_factor=1.0):
    return RateMapBattery(
        name=battery.name,
        capacity_ah=battery.capacity_ah,
        cutoff_voltage_v=battery.cutoff_voltage_v,
        charge_voltage_v=battery.charge_voltage_v,
        max_current_a=battery.max_current_a,
        series=battery.series,
        parallel=battery.parallel,
        dod=battery.dod,
        ocv_v=battery.ocv_v,
        resistance_ohm=battery.resistance_ohm,
        resistance_factor=resistance_factor,
        capacity_factor=capacity_factor,
    )


def test_rate_map_resistance_factor_scales_voltage_sag(rate_map_battery):
    aged = _aged(rate_map_battery, resistance_factor=1.5)
    point = aged.state_at_current(state=BatteryState(soc=0.5), current_a=8.0)

    assert math.isclose(aged.resistance(0.5), 1.5 * 0.03)
    assert math.isclose(point.cell_voltage_v, 3.8 - 1.5 * 0.03 * 4.0)
    assert math.isclose(point.c_rate, 4.0 / 4.2)


def test_rate_map_capacity_factor_reduces_charge_and_energy(rate_map_battery):
    aged = _aged(rate_map_battery, capacity_factor=0.8)
    fresh_result = rate_map_battery.integrate_current_to_dod(
        state=BatteryState(soc=1.0), current_a=8.4, dod_final=0.5, max_step_s=60.0
    )
    aged_result = aged.integrate_current_to_dod(
        state=BatteryState(soc=1.0), current_a=8.4, dod_final=0.5, max_step_s=60.0
    )

    assert math.isclose(aged.capacity_as, 0.8 * 4.2 * 3600.0)
    assert math.isclose(aged.rated_current_a, 4.2)
    assert math.isclose(aged_result.time_s[-1], 0.8 * fresh_result.time_s[-1])
    assert math.isclose(aged_result.consumed_charge_ah, 0.8 * fresh_result.consumed_charge_ah)
    assert math.isclose(
        aged_result.delivered_energy_wh, 0.8 * fresh_result.delivered_energy_wh, rel_tol=1e-6
    )
    assert math.isclose(aged.energy_knockdown_dod(0.0, 0.5), rate_map_battery.energy_knockdown_dod(0.0, 0.5))


@pytest.mark.parametrize("factor", ["resistance_factor", "capacity_factor"])
@pytest.mark.parametrize("value", [0.0, -1.0, math.nan, math.inf])
def test_rate_map_rejects_invalid_ageing_factors(rate_map_battery, factor, value):
    with pytest.raises(ValueError, match=factor):
        _aged(rate_map_battery, **{factor: value})


def test_rate_map_loads_from_json(tmp_path):
    path = tmp_path / "battery.json"
    path.write_text(
        json.dumps(
            {
                "name": "JSON pack",
                "source": "test",
                "cell": {
                    "capacity_ah": 4.2,
                    "cutoff_voltage_v": 2.5,
                    "charge_voltage_v": 4.2,
                    "max_current_a": 20.0,
                },
                "curves": {
                    "dod": [0.0, 0.5, 1.0],
                    "ocv_v": [4.2, 3.8, 3.2],
                    "resistance_ohm": [0.02, 0.03, 0.05],
                },
            }
        ),
        encoding="utf-8",
    )

    battery = RateMapBattery.from_json(
        path, series=4, parallel=2, resistance_factor=1.2, capacity_factor=0.9
    )

    assert battery.name == "JSON pack"
    assert battery.source == "test"
    assert battery.series == 4
    assert battery.parallel == 2
    assert battery.resistance_factor == 1.2
    assert battery.capacity_factor == 0.9


def test_rate_map_loads_example_cell_dataset():
    path = PROJECT_ROOT / "pythrust" / "data" / "batteries" / "example_liion_cell.json"

    battery = RateMapBattery.from_json(path, series=4, parallel=2)
    point = battery.state_at_current(state=BatteryState(soc=0.5), current_a=8.4)

    assert battery.name == "Example Li-ion Cell"
    assert battery.series == 4
    assert battery.parallel == 2
    assert battery.capacity_ah == 4.2
    assert point.is_feasible is True
    assert math.isclose(point.cell_current_a, 4.2)


def test_rate_map_integrates_at_the_current_limit(rate_map_battery):
    limit_a = rate_map_battery.max_current_a * rate_map_battery.parallel
    state = BatteryState(soc=0.9)
    assert rate_map_battery.state_at_current(state, limit_a).is_feasible
    result = rate_map_battery.integrate_current(state, limit_a, 10.0)
    assert result.stop_reason == "duration_complete"
    beyond = rate_map_battery.integrate_current(state, 1.001 * limit_a, 10.0)
    assert beyond.stop_reason == "current_limit"


def test_rate_map_charging_at_constant_voltage_stops_full():
    pack = RateMapBattery(
        name="flat cell",
        capacity_ah=5.0,
        cutoff_voltage_v=3.0,
        charge_voltage_v=4.2,
        max_current_a=50.0,
        series=1,
        parallel=1,
        dod=[0.0, 1.0],
        ocv_v=[4.1, 3.5],
        resistance_ohm=[0.01, 0.01],
    )
    result = pack.integrate_voltage(BatteryState(soc=0.9), pack.charge_voltage_v, 7200.0)
    assert result.stop_reason == "dod_limit"
    assert result.final_state.soc == pytest.approx(1.0)
    assert result.consumed_charge_ah == pytest.approx(-0.5, rel=1e-6)
