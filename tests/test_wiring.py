"""Tests for the resistances between the battery and the motor."""

from dataclasses import replace
import math

import pytest

from pythrust.battery import BatteryNetwork, BatteryState, FixedVoltageBattery, RateMapBattery
from pythrust.motor import MotorSpec
from pythrust.propeller import PropellerDataPoint, TablePropeller
from pythrust.propulsion import BusSolver, PropulsionSolver, PropulsionUnit, SystemSpec, wire_resistance_ohm

MOTOR = MotorSpec(kv_rpm_per_v=980.0, resistance_ohm=0.06, no_load_current_a=1.2, current_max_a=60.0)
PROPELLER = TablePropeller(
    0.254, {5000.0: [PropellerDataPoint(j=0.0, ct=0.11, cp=0.055), PropellerDataPoint(j=0.8, ct=0.02, cp=0.01)]}
)
PACK = RateMapBattery(
    name="3S pack",
    capacity_ah=4.2,
    cutoff_voltage_v=3.0,
    charge_voltage_v=4.2,
    max_current_a=80.0,
    series=3,
    parallel=1,
    dod=[0.0, 1.0],
    ocv_v=[4.1, 3.5],
    resistance_ohm=[0.004, 0.004],
)


def _solve(system, throttle, battery=FixedVoltageBattery(voltage_v=11.1), state=None):
    point = PropulsionSolver().solve_operating_point(
        motor=MOTOR,
        battery=battery,
        battery_state=state,
        system=system,
        propeller=PROPELLER,
        rho=1.225,
        airspeed_mps=5.0,
        throttle=throttle,
    )
    assert point.is_feasible
    return point


def test_copper_wire_resistance():
    # The resistance per length of a round 12 AWG wire in ASTM B258: 5.21 ohm/km at 20 C.
    area_m2 = math.pi / 4 * 2.053e-3**2

    assert wire_resistance_ohm(1.0, area_m2) == pytest.approx(5.21e-3, rel=1e-3)
    assert wire_resistance_ohm(2.0, area_m2) == pytest.approx(2 * wire_resistance_ohm(1.0, area_m2))
    assert wire_resistance_ohm(1.0, area_m2, temperature_c=120.0) == pytest.approx(5.21e-3 * 1.393, rel=1e-3)


@pytest.mark.parametrize("arguments", [(-1.0, 1e-6), (1.0, 0.0), (math.nan, 1e-6), (1.0, math.inf)])
def test_impossible_wire_is_rejected(arguments):
    with pytest.raises(ValueError, match="must be finite"):
        wire_resistance_ohm(*arguments)


@pytest.mark.parametrize("throttle", [0.4, 0.7, 1.0])
def test_wires_from_the_battery_act_as_a_resistance_of_the_battery(throttle):
    full = BatteryState(soc=1.0)
    wired = _solve(SystemSpec(0.01, supply_resistance_ohm=0.012), throttle, PACK, full)
    # The pack's three cells take the 12 mohm of the wires as 4 mohm each.
    larger = _solve(SystemSpec(0.01), throttle, replace(PACK, resistance_ohm=[0.008, 0.008]), full)

    assert wired.rpm == pytest.approx(larger.rpm)
    assert wired.battery_current_a == pytest.approx(larger.battery_current_a)
    lost_w = wired.battery_current_a**2 * 0.012
    assert wired.battery_power_w == pytest.approx(larger.battery_power_w + lost_w)


def test_a_resistance_counts_for_less_on_the_battery_side_at_part_throttle():
    battery_side, motor_side = SystemSpec(0.0, supply_resistance_ohm=0.03), SystemSpec(0.03)

    assert _solve(battery_side, 1.0).rpm == pytest.approx(_solve(motor_side, 1.0).rpm)
    assert _solve(battery_side, 0.5).rpm > _solve(motor_side, 0.5).rpm


def test_bus_feeds_the_loss_in_the_wires():
    unit = PropulsionUnit(MOTOR, PROPELLER, SystemSpec(0.01, supply_resistance_ohm=0.012))
    network = BatteryNetwork.single(PACK)

    bus = BusSolver().solve(network, network.full_state(), [unit, unit], [0.6, 0.6], rho=1.225, airspeed_mps=5.0)

    point = bus.units[0]
    wires_w = point.motor_current_a**2 * 0.01 + point.battery_current_a**2 * 0.012
    assert bus.is_feasible
    assert bus.power_w == pytest.approx(2 * (point.motor_power_w + wires_w))


def test_negative_supply_resistance_is_rejected():
    with pytest.raises(ValueError, match="supply_resistance_ohm"):
        SystemSpec(supply_resistance_ohm=-0.01)
