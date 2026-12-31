"""Electrical system model data structures."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Optional


@dataclass(frozen=True)
class SystemSpec:
    """Speed controller and wiring between the battery and one motor.

    Units:
    - resistance_ohm: ohm, in series with the motor: the controller and the
      wires from it to the motor, which carry the motor current
    - supply_resistance_ohm: ohm, the wires from the battery to the controller,
      which carry the battery current: the motor current times the throttle
    - max_current_a: A, continuous motor-side current limit of the speed
      controller; ``None`` for no controller limit
    """

    resistance_ohm: float = 0.0
    max_current_a: Optional[float] = None
    supply_resistance_ohm: float = 0.0

    def __post_init__(self) -> None:
        for name in ("resistance_ohm", "supply_resistance_ohm"):
            value = getattr(self, name)
            if not math.isfinite(value) or value < 0.0:
                raise ValueError(f"{name} must be finite and non-negative")
        if self.max_current_a is not None and not (
            math.isfinite(self.max_current_a) and self.max_current_a > 0.0
        ):
            raise ValueError("max_current_a must be finite and positive")


# Annealed copper at 20 C, IEC 60028: 58 MS/m, and 0.00393 1/K.
_COPPER_RESISTIVITY_OHM_M = 1.0 / 58.0e6
_COPPER_TEMPERATURE_COEFFICIENT_PER_K = 0.00393


def wire_resistance_ohm(length_m: float, area_m2: float, temperature_c: float = 20.0) -> float:
    """Resistance of a copper wire of ``length_m`` with a conductor area of ``area_m2``.

    The current of a battery flows there and back, so its wires are twice as long as
    the way to the controller.
    """
    if not math.isfinite(length_m) or length_m < 0.0:
        raise ValueError("length_m must be finite and non-negative")
    if not (math.isfinite(area_m2) and area_m2 > 0.0):
        raise ValueError("area_m2 must be finite and positive")
    warming = 1.0 + _COPPER_TEMPERATURE_COEFFICIENT_PER_K * (temperature_c - 20.0)
    return _COPPER_RESISTIVITY_OHM_M * warming * length_m / area_m2
