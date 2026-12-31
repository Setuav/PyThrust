import math

import pytest

from pythrust.battery import FixedVoltageBattery
from pythrust.motor import MotorSpec
from pythrust.propulsion.models.operating_point import OperatingPoint
from pythrust.propulsion.models.system import SystemSpec


def test_motor_spec_no_load_current():
    # 1. Base case: rpm <= 0
    motor = MotorSpec(
        kv_rpm_per_v=980.0,
        resistance_ohm=0.06,
        no_load_current_a=1.2,
        current_max_a=30.0
    )
    assert motor.get_no_load_current(-10.0) == 1.2
    assert motor.get_no_load_current(0.0) == 1.2

    # 2. First-order model: constant no-load current at any speed
    assert motor.get_no_load_current(4900.0) == 1.2

    # 3. Drela's quadratic speed model
    # omega = rpm * pi / 30 = 3000 * pi / 30 = 100 * pi
    # Io = Io0 + Io1 * omega + Io2 * omega^2
    motor_drela = MotorSpec(
        kv_rpm_per_v=980.0,
        resistance_ohm=0.06,
        no_load_current_a=1.2,
        current_max_a=30.0,
        no_load_current_linear=0.001,
        no_load_current_quadratic=0.00002
    )
    omega = 3000.0 * (math.pi / 30.0)
    expected_drela = 1.2 + 0.001 * omega + 0.00002 * (omega ** 2)
    assert math.isclose(motor_drela.get_no_load_current(3000.0), expected_drela)


def test_motor_spec_winding_resistance():
    # 1. Base case: resistance_quadratic <= 0
    motor = MotorSpec(
        kv_rpm_per_v=980.0,
        resistance_ohm=0.06,
        no_load_current_a=1.2,
        current_max_a=30.0
    )
    assert motor.get_winding_resistance(10.0) == 0.06
    assert motor.get_winding_resistance(-5.0) == 0.06

    # 2. Quadratic resistance (resistance_quadratic > 0)
    # R = R_base + R_quad * I^2 = 0.06 + 0.002 * 10^2 = 0.06 + 0.2 = 0.26
    motor_quad = MotorSpec(
        kv_rpm_per_v=980.0,
        resistance_ohm=0.06,
        no_load_current_a=1.2,
        current_max_a=30.0,
        resistance_quadratic=0.002
    )
    assert math.isclose(motor_quad.get_winding_resistance(10.0), 0.26)


def test_other_specs():
    battery = FixedVoltageBattery(voltage_v=11.1, discharge_efficiency=0.98)
    assert battery.voltage_v == 11.1
    assert battery.discharge_efficiency == 0.98

    system = SystemSpec(resistance_ohm=0.015)
    assert system.resistance_ohm == 0.015


def test_operating_point():
    op = OperatingPoint(
        rpm=8000.0,
        advance_ratio=0.4,
        ct=0.08,
        cp=0.04,
        thrust_n=15.0,
        torque_nm=0.3,
        shaft_power_w=250.0,
        motor_power_w=300.0,
        battery_power_w=310.0,
        motor_current_a=25.0,
        motor_voltage_v=12.0,
        is_feasible=True,
        propeller_efficiency=0.65,
        motor_efficiency=0.83,
        system_efficiency=0.5395,
        battery_voltage_v=11.1,
        battery_current_a=27.9,
        battery_c_rate=6.64,
        battery_efficiency=0.98,
    )
    assert op.rpm == 8000.0
    assert op.is_feasible is True
    assert op.infeasible_reason is None
    assert op.propeller_efficiency == 0.65
    assert op.motor_efficiency == 0.83
    assert op.system_efficiency == 0.5395
    assert op.battery_voltage_v == 11.1
    assert op.battery_current_a == 27.9
    assert op.battery_c_rate == 6.64
    assert op.battery_efficiency == 0.98

    # Test default values
    op_default = OperatingPoint(
        rpm=8000.0,
        advance_ratio=0.4,
        ct=0.08,
        cp=0.04,
        thrust_n=15.0,
        torque_nm=0.3,
        shaft_power_w=250.0,
        motor_power_w=300.0,
        battery_power_w=310.0,
        motor_current_a=25.0,
        motor_voltage_v=12.0,
        is_feasible=True
    )
    assert op_default.propeller_efficiency == 0.0
    assert op_default.motor_efficiency == 0.0
    assert op_default.system_efficiency == 0.0
    assert op_default.battery_voltage_v == 0.0
    assert op_default.battery_current_a == 0.0
    assert op_default.battery_c_rate == 0.0
    assert op_default.battery_efficiency == 1.0


def test_datasheet_motor_keeps_the_datasheet_values_at_no_load():
    motor = MotorSpec.from_datasheet(
        kv_rpm_per_v=860.0, resistance_ohm=0.0258, no_load_current_a=1.3, current_max_a=65.0
    )

    assert motor.kv_rpm_per_v * motor.torque_constant_kv_ratio == pytest.approx(860.0)
    assert motor.torque_constant_kv_ratio == 1.11
    assert motor.get_winding_resistance(0.0) == 0.0258
    assert motor.get_winding_resistance(65.0) == pytest.approx(1.76 * 0.0258)
    assert motor.no_load_current_a == 1.3
    assert motor.current_max_a == 65.0


def test_datasheet_motor_gives_a_bench_test_better_than_the_first_order_model():
    # T-Motor's bench table of the AT3520 KV720 at full throttle.
    voltage_v, current_a, rpm, torque_nm = 17.62, 58.9, 9211.0, 0.845
    datasheet = dict(kv_rpm_per_v=720.0, resistance_ohm=0.02, no_load_current_a=1.6, current_max_a=70.0)
    errors = []
    for motor in (MotorSpec(**datasheet), MotorSpec.from_datasheet(**datasheet)):
        kt = 30.0 / (math.pi * motor.kv_rpm_per_v * motor.torque_constant_kv_ratio)
        current = torque_nm / kt + motor.no_load_current_a
        voltage = rpm / motor.kv_rpm_per_v + current * motor.get_winding_resistance(current)
        errors.append((abs(voltage / voltage_v - 1), abs(voltage * current / (voltage_v * current_a) - 1)))

    (voltage_first, power_first), (voltage_second, power_second) = errors
    assert voltage_second < 0.5 * voltage_first
    assert power_second < 0.5 * power_first


def test_datasheet_motor_without_a_current_limit_has_a_constant_resistance():
    assert MotorSpec.from_datasheet(860.0, 0.0258, 1.3, math.inf).resistance_quadratic == 0.0
    with pytest.raises(ValueError, match="current_max_a"):
        MotorSpec.from_datasheet(860.0, 0.0258, 1.3, 0.0)
