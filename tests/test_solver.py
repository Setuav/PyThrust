import math
import pytest
from pythrust.battery import BatteryState, FixedVoltageBattery, RateMapBattery
from pythrust.motor import MotorSpec
from pythrust.propeller import (
    BladeElementPropeller,
    PropellerDataPoint,
    TablePropeller,
    generic_blade,
)
from pythrust.propulsion.models import (
    SystemSpec
)
from pythrust.propulsion.solver import PropulsionSolver, SolverConfig


@pytest.fixture
def test_setup():
    motor = MotorSpec(
        kv_rpm_per_v=980.0,
        resistance_ohm=0.06,
        no_load_current_a=1.2,
        current_max_a=30.0,
        torque_constant_kv_ratio=1.0,
        magnetic_lag_tau=0.0001
    )
    battery = FixedVoltageBattery(voltage_v=11.1, discharge_efficiency=0.98)
    system = SystemSpec(resistance_ohm=0.015)
    
    data = {
        1000.0: [
            PropellerDataPoint(j=0.0, ct=0.11, cp=0.055),
            PropellerDataPoint(j=0.4, ct=0.08, cp=0.04),
            PropellerDataPoint(j=0.8, ct=0.02, cp=0.01)
        ],
        8000.0: [
            PropellerDataPoint(j=0.0, ct=0.12, cp=0.06),
            PropellerDataPoint(j=0.4, ct=0.09, cp=0.045),
            PropellerDataPoint(j=0.8, ct=0.03, cp=0.015)
        ]
    }
    
    propeller = TablePropeller(diameter_m=0.254, data_by_rpm=data)
    
    return motor, battery, system, propeller


def test_solver_zero_throttle(test_setup):
    motor, battery, system, propeller = test_setup
    solver = PropulsionSolver()
    
    op = solver.solve_operating_point(
        motor=motor,
        battery=battery,
        system=system,
        propeller=propeller,
        rho=1.225,
        airspeed_mps=0.0,
        throttle=0.0
    )
    
    assert op.rpm == 0.0
    assert op.is_feasible is False
    assert op.infeasible_reason == "throttle<=0"
    assert op.battery_voltage_v == battery.voltage_v
    assert op.battery_current_a == 0.0
    assert op.battery_c_rate == 0.0
    assert op.battery_efficiency == battery.discharge_efficiency


def test_solver_successful_solve(test_setup):
    motor, battery, system, propeller = test_setup
    solver = PropulsionSolver()
    
    # Use static thrust (airspeed = 0.0) to avoid numeric edge issues on J
    op = solver.solve_operating_point(
        motor=motor,
        battery=battery,
        system=system,
        propeller=propeller,
        rho=1.225,
        airspeed_mps=0.0,
        throttle=0.8
    )
    
    # It should successfully converge to a positive RPM and be feasible
    assert op.is_feasible is True
    assert op.rpm > 0.0
    assert op.advance_ratio == 0.0
    assert op.ct > 0.0
    assert op.cp > 0.0
    assert op.thrust_n > 0.0
    assert op.torque_nm > 0.0
    
    # Test backing variables consistency
    # V_applied = 0.8 * 11.1 = 8.88V
    # V_motor + I * R_sys = V_applied
    v_applied = 0.8 * battery.voltage_v
    v_motor = op.motor_voltage_v
    i_sys = op.motor_current_a
    assert math.isclose(v_motor + i_sys * system.resistance_ohm, v_applied, rel_tol=1e-3)
    assert math.isclose(op.battery_voltage_v, battery.voltage_v)
    assert math.isclose(op.battery_current_a, op.battery_power_w / battery.voltage_v)
    assert op.battery_c_rate == 0.0
    assert op.battery_efficiency == battery.discharge_efficiency


def test_solver_rate_map_matches_fixed_voltage_when_voltage_is_flat(test_setup):
    motor, battery, system, propeller = test_setup
    solver = PropulsionSolver()
    state = BatteryState(soc=0.5)
    rate_map = RateMapBattery(
        name="flat voltage",
        capacity_ah=4.2,
        cutoff_voltage_v=2.5,
        charge_voltage_v=4.2,
        max_current_a=1000.0,
        series=3,
        parallel=1,
        dod=[0.0, 1.0],
        ocv_v=[battery.voltage_v / 3.0, battery.voltage_v / 3.0],
        resistance_ohm=[1e-12, 1e-12],
    )

    fixed_op = solver.solve_operating_point(
        motor=motor,
        battery=battery,
        system=system,
        propeller=propeller,
        rho=1.225,
        airspeed_mps=0.0,
        throttle=0.8,
    )
    rate_map_op = solver.solve_operating_point(
        motor=motor,
        battery=rate_map,
        battery_state=state,
        system=system,
        propeller=propeller,
        rho=1.225,
        airspeed_mps=0.0,
        throttle=0.8,
    )

    assert rate_map_op.is_feasible is True
    assert math.isclose(rate_map_op.rpm, fixed_op.rpm, rel_tol=1e-6)
    assert math.isclose(rate_map_op.battery_voltage_v, battery.voltage_v, rel_tol=1e-6)
    assert math.isclose(rate_map_op.battery_current_a, 0.8 * rate_map_op.motor_current_a, rel_tol=1e-6)
    assert rate_map_op.battery_c_rate > 0.0
    assert math.isclose(rate_map_op.battery_efficiency, 1.0, rel_tol=1e-9)


def test_solver_rate_map_voltage_changes_with_state_of_charge(test_setup):
    motor, _, system, propeller = test_setup
    solver = PropulsionSolver()
    battery = RateMapBattery(
        name="soc-sensitive voltage",
        capacity_ah=4.2,
        cutoff_voltage_v=2.5,
        charge_voltage_v=4.2,
        max_current_a=1000.0,
        series=3,
        parallel=2,
        dod=[0.0, 1.0],
        ocv_v=[4.1, 3.4],
        resistance_ohm=[0.01, 0.03],
    )

    high_soc = solver.solve_operating_point(
        motor=motor,
        battery=battery,
        battery_state=BatteryState(soc=1.0),
        system=system,
        propeller=propeller,
        rho=1.225,
        airspeed_mps=0.0,
        throttle=0.8,
    )
    low_soc = solver.solve_operating_point(
        motor=motor,
        battery=battery,
        battery_state=BatteryState(soc=0.2),
        system=system,
        propeller=propeller,
        rho=1.225,
        airspeed_mps=0.0,
        throttle=0.8,
    )

    assert high_soc.is_feasible is True
    assert low_soc.is_feasible is True
    assert high_soc.rpm > low_soc.rpm
    assert high_soc.battery_voltage_v > low_soc.battery_voltage_v
    assert high_soc.battery_current_a > 0.0
    assert low_soc.battery_current_a > 0.0
    assert high_soc.battery_c_rate > 0.0
    assert low_soc.battery_c_rate > 0.0
    assert 0.0 < high_soc.battery_efficiency <= 1.0
    assert 0.0 < low_soc.battery_efficiency <= 1.0


def test_solver_rate_map_requires_battery_state(test_setup):
    motor, _, system, propeller = test_setup
    solver = PropulsionSolver()
    battery = RateMapBattery(
        name="requires state",
        capacity_ah=4.2,
        cutoff_voltage_v=2.5,
        charge_voltage_v=4.2,
        max_current_a=1000.0,
        series=3,
        parallel=1,
        dod=[0.0, 1.0],
        ocv_v=[4.1, 3.4],
        resistance_ohm=[0.01, 0.03],
    )

    with pytest.raises(ValueError, match="battery_state"):
        solver.solve_operating_point(
            motor=motor,
            battery=battery,
            system=system,
            propeller=propeller,
            rho=1.225,
            airspeed_mps=0.0,
            throttle=0.8,
        )


def test_solver_current_limit_exceeded(test_setup):
    motor, battery, system, propeller = test_setup
    # Create a motor with a very low current limit to force current_limit infeasibility
    low_limit_motor = MotorSpec(
        kv_rpm_per_v=motor.kv_rpm_per_v,
        resistance_ohm=motor.resistance_ohm,
        no_load_current_a=motor.no_load_current_a,
        current_max_a=1.0  # Extremely low current limit
    )
    
    solver = PropulsionSolver()
    op = solver.solve_operating_point(
        motor=low_limit_motor,
        battery=battery,
        system=system,
        propeller=propeller,
        rho=1.225,
        airspeed_mps=0.0,
        throttle=0.9
    )
    
    assert op.is_feasible is False
    assert op.infeasible_reason == "current_limit"


def test_solver_no_bracket(test_setup):
    motor, battery, system, propeller = test_setup
    # Set high airspeed, so at low RPM the advance ratio is huge (past J_max)
    # causing cp <= 0 and evaluate_state returning inf, or v_motor > v_applied.
    solver = PropulsionSolver()
    op = solver.solve_operating_point(
        motor=motor,
        battery=battery,
        system=system,
        propeller=propeller,
        rho=1.225,
        airspeed_mps=100.0,  # Unrealistic high speed
        throttle=0.1         # Very low throttle
    )
    
    assert op.is_feasible is False
    assert op.infeasible_reason == "no_bracket"


def test_solver_brackets_above_windmilling_data(test_setup):
    """Propeller data ending in the windmilling region must not hide a valid root."""
    motor, battery, system, _ = test_setup
    points = [
        PropellerDataPoint(j=0.0, ct=0.11, cp=0.055),
        PropellerDataPoint(j=0.4, ct=0.08, cp=0.045),
        PropellerDataPoint(j=0.8, ct=0.02, cp=0.02),
        PropellerDataPoint(j=1.0, ct=-0.02, cp=-0.005),
    ]
    windmilling = TablePropeller(diameter_m=0.254, data_by_rpm={1000.0: list(points), 8000.0: list(points)})

    op = PropulsionSolver().solve_operating_point(
        motor=motor,
        battery=battery,
        system=system,
        propeller=windmilling,
        rho=1.225,
        airspeed_mps=20.0,
        throttle=1.0,
    )

    assert op.is_feasible is True
    assert 0.0 < op.advance_ratio < 0.8
    assert op.thrust_n > 0.0


def test_table_propeller_max_advance_ratio(test_setup):
    _, _, _, propeller = test_setup
    
    # 1. Standard estimation
    # j_max values from data: 0.8 at 1000.0 RPM, 0.8 at 8000.0 RPM.
    # List of j_maxes is [0.8, 0.8]. Sorted.
    # len is 2. start = 2 // 4 = 0.
    # Should return j_maxes[0] = 0.8
    assert propeller.max_advance_ratio == 0.8
    
    # 2. Empty data_by_rpm
    assert TablePropeller(diameter_m=0.254, data_by_rpm={}).max_advance_ratio == 0.6


def test_solver_efficiencies(test_setup):
    motor, battery, system, propeller = test_setup
    # Configure higher rpm_min to prevent rpm_min J from exceeding j_max and returning inf
    solver = PropulsionSolver(SolverConfig(rpm_min=2000.0))

    # 1. Static case (airspeed = 0)
    op_static = solver.solve_operating_point(
        motor=motor,
        battery=battery,
        system=system,
        propeller=propeller,
        rho=1.225,
        airspeed_mps=0.0,
        throttle=0.8
    )
    assert op_static.is_feasible is True
    assert op_static.propeller_efficiency == 0.0
    assert op_static.system_efficiency == 0.0
    assert 0.0 < op_static.motor_efficiency <= 1.0

    # 2. Dynamic case (airspeed = 5.0 m/s)
    op_dynamic = solver.solve_operating_point(
        motor=motor,
        battery=battery,
        system=system,
        propeller=propeller,
        rho=1.225,
        airspeed_mps=5.0,
        throttle=0.8
    )
    assert op_dynamic.is_feasible is True
    # Efficiencies should be positive and physically reasonable
    assert 0.0 < op_dynamic.propeller_efficiency <= 1.0
    assert 0.0 < op_dynamic.motor_efficiency <= 1.0
    assert 0.0 < op_dynamic.system_efficiency <= 1.0
    
    # System efficiency should be propeller_eff * motor_eff * battery_discharge_eff approximately
    # Since battery discharge efficiency is 0.98 and sys resistance is small:
    # eta_sys = (T * V) / P_battery. eta_motor = P_shaft / P_motor. eta_prop = (T * V) / P_shaft.
    # P_battery = (P_motor + I^2 * R_sys) / eta_batt_discharge.
    # Let's verify mathematically:
    expected_sys = op_dynamic.propeller_efficiency * op_dynamic.motor_efficiency
    # Since there are small electrical line losses (R_sys = 0.015) and battery efficiency (0.98),
    # actual system efficiency will be slightly lower than expected_sys.
    assert op_dynamic.system_efficiency <= expected_sys + 1e-5


def test_solver_invalid_efficiency(test_setup):
    motor, battery, system, propeller = test_setup
    
    # Create custom propeller data where Ct/Cp = 15.0 at J = 0.2
    # With J = 0.2, eta_prop = (Ct/Cp) * J = 15.0 * 0.2 = 3.0 (> 1.0)
    data = {
        8000.0: [
            PropellerDataPoint(j=0.0, ct=0.12, cp=0.06),
            PropellerDataPoint(j=0.2, ct=0.15, cp=0.01),
            PropellerDataPoint(j=0.8, ct=0.02, cp=0.01)
        ]
    }
    bad_propeller = TablePropeller(diameter_m=0.254, data_by_rpm=data)
    
    solver = PropulsionSolver(SolverConfig(rpm_min=2000.0))
    # Solve at airspeed = 5.0 m/s to land J near 0.2
    op = solver.solve_operating_point(
        motor=motor,
        battery=battery,
        system=system,
        propeller=bad_propeller,
        rho=1.225,
        airspeed_mps=5.0,
        throttle=0.8
    )
    
    # The solver should calculate the point but mark it infeasible
    assert op.is_feasible is False
    assert op.infeasible_reason == "invalid_efficiency"


def test_solver_preserves_first_infeasible_reason(test_setup):
    motor, battery, system, propeller = test_setup
    low_limit_motor = MotorSpec(
        kv_rpm_per_v=motor.kv_rpm_per_v,
        resistance_ohm=motor.resistance_ohm,
        no_load_current_a=motor.no_load_current_a,
        current_max_a=0.01,
    )
    data = {
        6000.0: [
            PropellerDataPoint(j=0.0, ct=0.12, cp=0.06),
            PropellerDataPoint(j=0.2, ct=0.15, cp=0.01),
            PropellerDataPoint(j=0.8, ct=0.02, cp=0.01),
        ]
    }
    bad_propeller = TablePropeller(diameter_m=0.254, data_by_rpm=data)
    solver = PropulsionSolver()
    rpm = 5.0 / (0.2 * propeller.diameter_m) * 60.0

    op = solver._build_point(
        motor=low_limit_motor,
        battery=battery,
        system=system,
        propeller=bad_propeller,
        rho=1.225,
        airspeed_mps=5.0,
        rpm=rpm,
        throttle=0.8,
    )

    assert op.is_feasible is False
    assert op.infeasible_reason == "current_limit"


class _LinearPropeller:
    """Ct and Cp fall linearly with the advance ratio and turn negative.

    Ct is zero at J = 0.667 and Cp at J = 0.833; the solver's search starts at
    J = 1.2, where both are negative, as for a windmilling propeller.
    """

    diameter_m = 0.254
    max_advance_ratio = 1.2

    def __init__(self):
        self.torques = []

    def thrust_torque(self, rho, airspeed_mps, rpm):
        n = rpm / 60.0
        j = airspeed_mps / (n * self.diameter_m)
        ct, cp = 0.10 - 0.15 * j, 0.05 - 0.06 * j
        torque = cp * rho * n**2 * self.diameter_m**5 / (2.0 * math.pi)
        self.torques.append(torque)
        return ct * rho * n**2 * self.diameter_m**4, torque


_SEARCH_MOTOR = MotorSpec(kv_rpm_per_v=1000.0, resistance_ohm=0.08, no_load_current_a=0.6, current_max_a=40.0)


def _rate_map_3s():
    from pythrust import dataset_dir

    return RateMapBattery.from_json(dataset_dir() / "batteries" / "example_liion_cell.json", series=3, parallel=1)


def test_search_keeps_negative_torque_and_finds_the_root():
    propeller = _LinearPropeller()

    point = PropulsionSolver().solve_operating_point(
        motor=_SEARCH_MOTOR, battery=FixedVoltageBattery(voltage_v=11.1), system=SystemSpec(resistance_ohm=0.02),
        propeller=propeller, rho=1.225, airspeed_mps=20.0, throttle=0.9,
    )

    assert any(torque < 0.0 for torque in propeller.torques)
    assert point.is_feasible
    assert point.thrust_n > 0.0


@pytest.mark.parametrize("throttle", [0.4, 0.6])
def test_root_with_negative_thrust_is_infeasible(throttle):
    point = PropulsionSolver().solve_operating_point(
        motor=_SEARCH_MOTOR, battery=FixedVoltageBattery(voltage_v=11.1), system=SystemSpec(resistance_ohm=0.02),
        propeller=_LinearPropeller(), rho=1.225, airspeed_mps=20.0, throttle=throttle,
    )

    assert point.thrust_n < 0.0
    assert not point.is_feasible
    assert point.infeasible_reason == "invalid_coefficients"


def test_rate_map_battery_takes_negative_motor_current_in_the_search():
    point = PropulsionSolver().solve_operating_point(
        motor=_SEARCH_MOTOR, battery=_rate_map_3s(), battery_state=BatteryState(soc=0.9),
        system=SystemSpec(resistance_ohm=0.02), propeller=_LinearPropeller(), rho=1.225, airspeed_mps=20.0,
        throttle=0.4,
    )

    assert point.torque_nm < 0.0
    assert point.motor_current_a < 0.0
    assert point.infeasible_reason == "invalid_coefficients"


def test_solver_brackets_below_the_speed_a_blade_has_no_result_at():
    """Above the motor's no-load speed this blade's tip is faster than sound."""
    propeller = BladeElementPropeller(generic_blade(10 * 0.0254, 5 * 0.0254, 2))
    motor = MotorSpec.from_datasheet(1750.0, 0.04, 1.0, 1000.0)
    battery = FixedVoltageBattery(voltage_v=16.8)
    solve = PropulsionSolver().solve_operating_point
    points = [
        solve(motor, battery, SystemSpec(), model, 1.225, 0.0, 1.0)
        for model in (propeller, TablePropeller.from_blade_elements(propeller))
    ]
    assert all(point.is_feasible for point in points)
    # The table is within 3.1 % of the blade elements.
    assert points[0].thrust_n == pytest.approx(points[1].thrust_n, rel=0.031)


def test_a_static_table_has_no_point_in_flight():
    table = TablePropeller(0.254, {5000.0: [PropellerDataPoint(0.0, 0.1, 0.05)]})
    motor = MotorSpec(900.0, 0.05, 1.0, 40.0)
    battery = FixedVoltageBattery(voltage_v=14.8)
    solve = PropulsionSolver().solve_operating_point
    assert solve(motor, battery, SystemSpec(), table, 1.225, 0.0, 0.5).is_feasible
    flying = solve(motor, battery, SystemSpec(), table, 1.225, 5.0, 0.5)
    assert not flying.is_feasible
    assert flying.infeasible_reason == "no_bracket"
