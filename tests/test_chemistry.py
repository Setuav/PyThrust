"""Tests for the cell chemistries and the packs built from them."""

import numpy as np
import pytest

from pythrust.battery import CHEMISTRIES, BatteryState, cell_chemistry


def _pack(chemistry="LiPo", **values):
    return cell_chemistry(chemistry).pack(**{"series": 6, "parallel": 1, "cell_capacity_ah": 5.0, **values})


@pytest.mark.parametrize("name", CHEMISTRIES)
def test_chemistry_is_a_consistent_discharge_map(name):
    chemistry = cell_chemistry(name)

    assert chemistry.name == name
    assert (chemistry.dod[0], chemistry.dod[-1]) == (0.0, 1.0)
    assert all(b < a for a, b in zip(chemistry.ocv_v, chemistry.ocv_v[1:]))
    assert chemistry.ocv_v[0] <= chemistry.max_charge_voltage_v
    assert chemistry.ocv_v[-1] >= chemistry.cutoff_voltage_v
    assert chemistry.nominal_voltage_v <= chemistry.charge_voltage_v <= chemistry.max_charge_voltage_v
    assert min(chemistry.resistance_ratio) > 0.0
    assert chemistry.source


@pytest.mark.parametrize("name", CHEMISTRIES)
def test_default_pack_delivers_its_capacity_at_one_c(name):
    battery = _pack(name).rate_map()

    result = battery.integrate_c_rate(state=BatteryState(soc=1.0), c_rate=1.0, dt_s=3600.0, max_step_s=10.0)

    assert result.consumed_charge_ah > 0.9 * battery.capacity_ah


def test_curves_charged_to_the_reference_voltage_are_the_measured_curves():
    chemistry = cell_chemistry("LiPo")
    curves = chemistry.usable_curves(chemistry.max_charge_voltage_v)

    assert curves.dod == chemistry.dod
    assert curves.ocv_v == pytest.approx(chemistry.ocv_v)


def test_lower_charge_voltage_starts_further_down_the_curve():
    chemistry = cell_chemistry("LiPo")
    full = chemistry.usable_curves(4.35)
    standard = chemistry.usable_curves(4.2)

    rest_drop_v = chemistry.max_charge_voltage_v - chemistry.ocv_v[0]
    assert standard.ocv_v[0] == pytest.approx(4.2 - rest_drop_v)
    assert standard.ocv_v[-1] == pytest.approx(full.ocv_v[-1])
    assert (standard.dod[0], standard.dod[-1]) == (0.0, 1.0)
    assert standard.mean_ocv_v < full.mean_ocv_v


@pytest.mark.parametrize("name", CHEMISTRIES)
def test_a_pack_charged_to_less_holds_what_is_left_on_the_curve(name):
    full, less = _pack(name), _pack(name, charge_voltage_v=3.8)

    # The charge between the two starts of the discharge is what the pack lacks.
    chemistry = full.chemistry
    rest_drop_v = chemistry.max_charge_voltage_v - chemistry.ocv_v[0]
    full_dod, less_dod = (
        np.interp(v - rest_drop_v, chemistry.ocv_v[::-1], chemistry.dod[::-1])
        for v in (chemistry.charge_voltage_v, 3.8)
    )
    left = (1.0 - less_dod) / (1.0 - full_dod)
    assert left < 0.9
    assert full.rate_map().capacity_ah == 5.0
    assert less.rate_map().capacity_ah == pytest.approx(5.0 * left)
    assert less.energy_wh == pytest.approx(less.curves.mean_ocv_v * 5.0 * left * 6)
    # The cells themselves are the same.
    assert less.capacity_ah == full.capacity_ah
    assert less.mass_kg == full.mass_kg
    assert less.max_current_a == full.max_current_a


@pytest.mark.parametrize("voltage_v", [3.6, 4.4])
def test_charge_voltage_outside_the_chemistry_is_rejected(voltage_v):
    with pytest.raises(ValueError, match="outside"):
        cell_chemistry("LiPo").usable_curves(voltage_v)


def test_cell_properties_scale_with_capacity():
    chemistry = cell_chemistry("LiPo")
    small, large = _pack(cell_capacity_ah=2.5), _pack(cell_capacity_ah=10.0)

    assert small.cell_resistance_ohm == pytest.approx(4.0 * large.cell_resistance_ohm)
    assert large.cell_resistance_ohm == pytest.approx(chemistry.resistance_mohm_ah / 1000.0 / 10.0)
    assert large.max_current_a == pytest.approx(4.0 * small.max_current_a)
    assert large.mass_kg == pytest.approx(small.mass_kg * 4.0**chemistry.mass_exponent)


def test_rate_map_is_the_pack():
    pack = _pack(cell_capacity_ah=6.5, parallel=2)
    battery = pack.rate_map()
    full = BatteryState(soc=1.0)

    assert battery.resistance(0.5) == pytest.approx(pack.cell_resistance_ohm)
    assert battery.max_current_a * 2 == pytest.approx(pack.max_current_a)
    assert pack.resistance_ohm == pytest.approx(pack.cell_resistance_ohm * 6 / 2)
    assert battery.terminal_voltage(0.0, full) == pytest.approx(6 * pack.curves.ocv_v[0])
    # The energy of a discharge too slow to lose any in the resistance.
    slow = battery.integrate_c_rate_to_dod(state=full, c_rate=1e-4, dod_final=1.0, max_step_s=1e5)
    assert slow.delivered_energy_wh == pytest.approx(pack.energy_wh, rel=1e-3)


def test_given_values_replace_the_typical_ones():
    pack = _pack(charge_voltage_v=4.35, cell_resistance_ohm=0.003, c_rate=25.0, mass_kg=0.7)

    assert pack.full_voltage_v == pytest.approx(4.35 * 6)
    assert pack.cell_resistance_ohm == 0.003
    assert pack.max_current_a == pytest.approx(25.0 * 5.0)
    assert pack.mass_kg == 0.7
    assert pack.energy_wh > _pack().energy_wh


def test_unknown_chemistry_is_rejected():
    with pytest.raises(ValueError, match="not supported"):
        cell_chemistry("NiCd")
