"""Unit tests for OpenMDAO PropulsionComponent wrapper."""

from __future__ import annotations

from pathlib import Path
import pytest
import openmdao.api as om

from pythrust.battery import FixedVoltageBattery
from pythrust.io import read_apc
from pythrust.motor import MotorSpec
from pythrust.propulsion import (
    PropulsionSolver,
    SystemSpec,
)
from pythrust.openmdao import PropulsionComponent

_APC_FILE = Path(__file__).parent / "data" / "PER3_13x65E.dat"


@pytest.fixture(scope="module")
def propeller():
    return read_apc(_APC_FILE)


def test_propulsion_component_runs(propeller):
    # 1. Run the raw solver as ground truth
    motor = MotorSpec(
        kv_rpm_per_v=860.0,
        resistance_ohm=0.0258,
        no_load_current_a=1.3,
        current_max_a=65.0,
    )
    battery = FixedVoltageBattery(voltage_v=14.8)
    system = SystemSpec(resistance_ohm=0.095)
    
    solver = PropulsionSolver()
    op_ref = solver.solve_operating_point(
        motor=motor,
        battery=battery,
        system=system,
        propeller=propeller.scaled(0.3302),
        rho=1.225,
        airspeed_mps=0.0,
        throttle=0.7,
    )
    assert op_ref.is_feasible

    # 2. Setup OpenMDAO problem
    prob = om.Problem()
    model = prob.model

    comp = PropulsionComponent(propeller=propeller)
    model.add_subsystem('prop', comp, promotes=['*'])

    prob.setup()

    # Set inputs
    prob.set_val('kv_rpm_per_v', 860.0)
    prob.set_val('resistance_ohm', 0.0258)
    prob.set_val('no_load_current_a', 1.3)
    prob.set_val('current_max_a', 65.0)
    prob.set_val('voltage_v', 14.8)
    prob.set_val('resistance_system_ohm', 0.095)
    prob.set_val('diameter_m', 0.3302)
    prob.set_val('throttle', 0.7)
    prob.set_val('rho', 1.225)
    prob.set_val('airspeed_mps', 0.0)

    # Solve / run
    prob.run_model()

    # Get outputs
    rpm_val = prob.get_val('rpm')[0]
    thrust_val = prob.get_val('thrust_n')[0]
    is_feasible_val = prob.get_val('is_feasible')[0]

    # Verify matching values
    assert rpm_val == pytest.approx(op_ref.rpm, abs=1e-2)
    assert thrust_val == pytest.approx(op_ref.thrust_n, rel=1e-3)
    assert is_feasible_val == 1.0


@pytest.mark.parametrize("throttle", [0.7, 1.0])
def test_partials_follow_the_solver(propeller, throttle):
    def rpm(at):
        return PropulsionSolver().solve_operating_point(
            motor=MotorSpec(860.0, 0.0258, 1.3, 200.0),
            battery=FixedVoltageBattery(voltage_v=14.8),
            system=SystemSpec(resistance_ohm=0.095),
            propeller=propeller.scaled(0.3302),
            rho=1.225,
            airspeed_mps=0.0,
            throttle=at,
        ).rpm

    prob = om.Problem()
    prob.model.add_subsystem('prop', PropulsionComponent(propeller=propeller), promotes=['*'])
    prob.setup()
    prob.set_val('current_max_a', 200.0)
    prob.set_val('resistance_system_ohm', 0.095)
    prob.set_val('throttle', throttle)
    prob.run_model()
    slope = prob.compute_totals(of=['rpm'], wrt=['throttle'])['rpm', 'throttle'][0, 0]
    assert slope == pytest.approx((rpm(throttle) - rpm(throttle - 1e-3)) / 1e-3, rel=1e-2)


def test_every_input_of_the_motor_and_the_wiring_counts(propeller):
    values = {
        'torque_constant_kv_ratio': 1.1,
        'magnetic_lag_tau': 2e-6,
        'no_load_current_linear': 1e-3,
        'no_load_current_quadratic': 1e-6,
        'resistance_quadratic': 1e-6,
        'supply_resistance_ohm': 0.01,
        'controller_current_max_a': 20.0,
    }
    prob = om.Problem()
    prob.model.add_subsystem('prop', PropulsionComponent(propeller=propeller), promotes=['*'])
    prob.setup()
    prob.run_model()
    assert prob.get_val('is_feasible')[0] == 1.0
    for name, value in values.items():
        before = prob.get_val('rpm')[0], prob.get_val('is_feasible')[0]
        prob.set_val(name, value)
        prob.run_model()
        assert (prob.get_val('rpm')[0], prob.get_val('is_feasible')[0]) != before, name
    assert prob.get_val('is_feasible')[0] == 0.0
