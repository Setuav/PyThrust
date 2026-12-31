"""Blade geometry typical of a propeller size, for a propeller without data."""

from __future__ import annotations

import math

from .airfoils import apc_airfoil_polars
from .blade import BladeGeometry

# r/R and c/R: the mean of the three measured blades (APC 18x8E, APC 18x12E and RAM 18x12) of
# Moreira, Herzog and Breitsamter, "Wind Tunnel Investigation of Transient Propeller Loads for
# Non-Axial Inflow Conditions", Aerospace 11(4), 274, 2024, Figure 4 (CC BY 4.0).
_CHORDS = (
    (0.30, 0.129),
    (0.35, 0.140),
    (0.40, 0.146),
    (0.45, 0.149),
    (0.50, 0.149),
    (0.55, 0.147),
    (0.60, 0.143),
    (0.65, 0.137),
    (0.70, 0.130),
    (0.75, 0.121),
    (0.80, 0.110),
    (0.85, 0.097),
    (0.90, 0.083),
    (0.95, 0.064),
    (0.98, 0.046),
)
# A pitch is that of the blade's flat lower side, while a blade angle is that of the chord line.
# Between them, on Clark Y: the angle of the longest edge of the convex hull of its lower side.
_CLARK_Y_LOWER_SIDE_RAD = math.radians(2.1)


def generic_blade(diameter_m: float, pitch_m: float, blade_count: int = 2) -> BladeGeometry:
    """Return a typical blade for a propeller known by its diameter, pitch and blade count.

    The pitch is the same all along the blade, the section is CLARK-Y with NeuralFoil
    polars and the chord is the mean of three measured blades. The validation page tells
    how far such a propeller is from measured ones.
    """
    for name, value in (("diameter_m", diameter_m), ("pitch_m", pitch_m)):
        if not (math.isfinite(value) and value > 0.0):
            raise ValueError(f"{name} must be positive, got {value}")
    if blade_count < 1:
        raise ValueError(f"blade_count must be at least 1, got {blade_count}")
    radius_m = 0.5 * diameter_m
    section = apc_airfoil_polars()["CLARK-Y"]
    return BladeGeometry(
        blade_count=blade_count,
        radius_m=radius_m,
        r_m=tuple(r * radius_m for r, _ in _CHORDS),
        chord_m=tuple(chord * radius_m for _, chord in _CHORDS),
        blade_angle_rad=tuple(
            math.atan(pitch_m / (2.0 * math.pi * r * radius_m)) + _CLARK_Y_LOWER_SIDE_RAD for r, _ in _CHORDS
        ),
        sections=(section,) * len(_CHORDS),
    )
