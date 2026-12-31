"""Propulsion model data structures."""

from .operating_point import OperatingPoint
from .system import SystemSpec, wire_resistance_ohm

__all__ = [
    "OperatingPoint",
    "SystemSpec",
    "wire_resistance_ohm",
]
