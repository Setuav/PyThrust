"""Tests for the generic blade and for tables made from blade elements."""

import math

import pytest

from pythrust.propeller import BladeElementPropeller, BladeGeometry, BladeSection, TablePropeller, generic_blade

INCH = 0.0254


def test_generic_blade_has_the_size_it_is_asked_for():
    blade = generic_blade(10 * INCH, 5 * INCH, blade_count=3)

    assert blade.blade_count == 3
    assert blade.radius_m == pytest.approx(5 * INCH)
    # The blade angle is that of the chord line, 2.1 degrees above the pitch's.
    r75 = 0.75 * blade.radius_m
    pitch_angle = math.atan(5 * INCH / (2 * math.pi * r75))
    assert blade.pitch_m == pytest.approx(2 * math.pi * r75 * math.tan(pitch_angle + math.radians(2.1)))


def test_generic_blades_of_one_shape_are_scaled():
    small, large = generic_blade(5 * INCH, 3 * INCH), generic_blade(10 * INCH, 6 * INCH)

    assert large.blade_angle_rad == pytest.approx(small.blade_angle_rad)
    assert large.chord_m == pytest.approx([2 * chord for chord in small.chord_m])


@pytest.mark.parametrize("size", [(0.0, 0.1), (0.2, 0.0), (0.2, math.nan), (math.inf, 0.1)])
def test_impossible_size_is_rejected(size):
    with pytest.raises(ValueError, match="must be positive"):
        generic_blade(*size)
    with pytest.raises(ValueError, match="blade_count"):
        generic_blade(0.2, 0.1, blade_count=0)


@pytest.mark.parametrize("size_in", [(5, 3), (20, 10), (10, 20)])
def test_table_of_a_blade_gives_what_its_blade_elements_give(size_in):
    propeller = BladeElementPropeller(generic_blade(size_in[0] * INCH, size_in[1] * INCH))
    table = TablePropeller.from_blade_elements(propeller)

    assert table.diameter_m == propeller.diameter_m
    top = table.rpm_levels[-1]
    assert top * math.pi / 60 * propeller.diameter_m == pytest.approx(0.7 * propeller.speed_of_sound)
    for speed in (0.13, 0.55, 0.93):
        rpm = speed * top
        for part in (0.0, 0.33, 0.62):
            airspeed = part * propeller.max_advance_ratio * rpm / 60 * propeller.diameter_m
            # The accuracy stated for the table in table.py.
            assert table.thrust_torque(1.225, airspeed, rpm) == pytest.approx(
                propeller.thrust_torque(1.225, airspeed, rpm), rel=0.031
            )


def test_blade_without_thrust_has_no_table():
    section = BladeSection(0.5, 5.8, -0.3, 1.2, 0.028, 0.05, 0.02, 0.5, 70000.0, -0.7)
    blade = BladeGeometry(2, 0.1, (0.02, 0.1), (0.02, 0.01), (-0.5, -0.5), (section, section))

    with pytest.raises(ValueError, match="no thrust"):
        TablePropeller.from_blade_elements(BladeElementPropeller(blade))
