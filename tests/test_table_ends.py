"""Tests for operating points near the end of a propeller table and for steps in a propeller model."""

import math

import pytest

from pythrust.battery import BatteryNetwork, FixedVoltageBattery, RateMapBattery
from pythrust.motor import MotorSpec
from pythrust.propeller import PropellerDataPoint, TablePropeller
from pythrust.propulsion import BusSolver, PropulsionSolver, PropulsionUnit, SystemSpec

MOTOR = MotorSpec(kv_rpm_per_v=900.0, resistance_ohm=0.03, no_load_current_a=0.8, current_max_a=200.0)


def _band(last_j):
    """Points every 0.1 of the lines ct = 0.10 - 0.12 J and cp = 0.05 - 0.04 J."""
    steps = [0.1 * index for index in range(round(last_j / 0.1) + 1)]
    return [PropellerDataPoint(j=j, ct=0.10 - 0.12 * j, cp=0.05 - 0.04 * j) for j in steps]


UNEVEN = TablePropeller(0.25, {4000.0: _band(0.5), 8000.0: _band(0.7), 12000.0: _band(0.8)})
EVEN = TablePropeller(0.25, {4000.0: _band(0.8), 8000.0: _band(0.8), 12000.0: _band(0.8)})


def _solve(propeller, airspeed_mps, throttle):
    return PropulsionSolver().solve_operating_point(
        motor=MOTOR,
        battery=FixedVoltageBattery(voltage_v=14.8),
        system=SystemSpec(resistance_ohm=0.01),
        propeller=propeller,
        rho=1.225,
        airspeed_mps=airspeed_mps,
        throttle=throttle,
    )


@pytest.mark.parametrize("rpm", [3000.0, 6000.0, 8000.0, 9000.0])
@pytest.mark.parametrize("advance_ratio", [0.45, 0.55, 0.65, 0.75])
def test_a_band_that_ends_early_goes_on_along_its_line(rpm, advance_ratio):
    assert UNEVEN.get_coefficients(rpm, advance_ratio) == pytest.approx(EVEN.get_coefficients(rpm, advance_ratio))


def test_no_coefficients_past_the_whole_table():
    assert UNEVEN.get_coefficients(6000.0, 0.81) == (0.0, 0.0)
    assert all(math.isnan(value) for value in UNEVEN.thrust_torque(1.225, 0.81 * 100.0 * 0.25, 6000.0))


def test_a_band_of_one_point_has_no_line_to_go_on_along():
    static = [PropellerDataPoint(j=0.0, ct=0.1, cp=0.05)]

    assert TablePropeller(0.25, {4000.0: static, 8000.0: _band(0.8)}).get_coefficients(4000.0, 0.4) == (0.0, 0.0)


@pytest.mark.parametrize("throttle", [0.5, 0.8, 1.0])
def test_thrust_falls_steadily_to_the_end_of_the_table(throttle):
    points = [_solve(UNEVEN, 0.25 * index, throttle) for index in range(200)]
    feasible = [point for point in points if point.is_feasible]
    count = len(feasible)

    assert all(point.is_feasible for point in points[:count])
    # The search reaches the last speeds of the table: ct = 0.004 at its largest advance ratio.
    assert feasible[-1].advance_ratio == pytest.approx(0.8, abs=0.02)
    steps = [a.thrust_n - b.thrust_n for a, b in zip(feasible, feasible[1:])]
    assert min(steps) > 0.0
    assert max(steps) < 0.05 * feasible[0].thrust_n


class _SteppedPropeller:
    """A propeller whose torque trebles at 8000 RPM."""

    diameter_m = 0.25
    max_advance_ratio = 1.0

    def thrust_torque(self, rho, airspeed_mps, rpm):
        torque_nm = 2.5e-9 * rpm**2
        return 40.0 * torque_nm, torque_nm * (3.0 if rpm > 8000.0 else 1.0)


def test_a_step_without_a_balance_of_voltages_is_infeasible():
    throttles = [0.4 + 0.02 * index for index in range(31)]
    points = [_solve(_SteppedPropeller(), 0.0, throttle) for throttle in throttles]

    assert {point.infeasible_reason for point in points} == {None, "no_convergence"}
    for throttle, point in zip(throttles, points):
        if point.is_feasible:
            assert point.motor_voltage_v + 0.01 * point.motor_current_a == pytest.approx(throttle * 14.8, abs=1e-8)


def test_a_bus_without_a_balance_of_voltages_is_infeasible():
    pack = RateMapBattery(
        name="4S pack",
        capacity_ah=5.0,
        cutoff_voltage_v=2.0,
        charge_voltage_v=4.2,
        max_current_a=500.0,
        series=4,
        parallel=1,
        dod=[0.0, 1.0],
        ocv_v=[4.1, 3.5],
        resistance_ohm=[0.01, 0.01],
    )
    network = BatteryNetwork.single(pack)
    unit = PropulsionUnit(MOTOR, _SteppedPropeller())
    found = set()
    for index in range(31):
        throttle = 0.4 + 0.02 * index
        bus = BusSolver().solve(network, network.full_state(), [unit], [throttle], rho=1.225, airspeed_mps=0.0)
        found.add(bus.is_feasible)
        if bus.is_feasible:
            assert bus.voltage_v == pytest.approx(bus.network.terminal_voltage_v)

    assert found == {True, False}


def test_throttle_above_one_is_infeasible():
    point = _solve(EVEN, 0.0, 1.5)

    assert not point.is_feasible
    assert point.infeasible_reason == "throttle>1"
    assert point.motor_current_a == 0.0


def test_a_band_never_gains_thrust_past_its_end():
    """The last two points of a measurement can be scatter at one advance ratio."""
    band = [PropellerDataPoint(0.1 * i, 0.10 - 0.02 * i, 0.05 - 0.005 * i) for i in range(6)]
    scattered = [*band, PropellerDataPoint(0.5001, 0.0004, 0.0251)]
    table = TablePropeller(0.254, {3000.0: scattered, 6000.0: _band(0.9)})
    thrust = [table.get_coefficients(3000.0, 0.5 + 0.01 * i)[0] for i in range(1, 40)]
    assert thrust[0] < 0.0004
    assert all(after < before for before, after in zip(thrust, thrust[1:]))
