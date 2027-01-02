"""Battery packs from the chemistry and the capacity of their cells.

Each file in ``data/chemistries`` holds the open-circuit voltage and the resistance
shape of a reference cell against depth of discharge, and the rules that give the
other cell properties from the capacity:

- resistance at half the usable depth of discharge is ``resistance_mohm_ah`` divided
  by the capacity: the resistance falls with the electrode area while the capacity
  grows with it (constant area-specific resistance);
- the continuous current is ``c_rate`` times the capacity;
- the pack mass per cell is ``mass_coefficient_g * capacity_ah ** mass_exponent``.
"""

from __future__ import annotations

from dataclasses import dataclass
from functools import cached_property, lru_cache
import json
from pathlib import Path

import numpy as np

from .rate_map import RateMapBattery

_DATA_DIR = Path(__file__).resolve().parents[1] / "data" / "chemistries"
_FILES = {"LiPo": "lipo.json", "Li-Ion": "li_ion.json"}

CHEMISTRIES = tuple(_FILES)
"""Names of the chemistries ``cell_chemistry`` knows."""


@dataclass(frozen=True)
class UsableCurves:
    """Cell curves over the usable depth of discharge from a given charge voltage.

    ``resistance_ratio`` is relative to the resistance at half the usable depth of
    discharge.
    """

    dod: tuple[float, ...]
    ocv_v: tuple[float, ...]
    resistance_ratio: tuple[float, ...]

    @property
    def mean_ocv_v(self) -> float:
        """Open-circuit voltage averaged over the charge: energy per charge."""
        ocv, dod = np.asarray(self.ocv_v), np.asarray(self.dod)
        return float(np.sum(0.5 * (ocv[1:] + ocv[:-1]) * np.diff(dod)))


@dataclass(frozen=True)
class CellChemistry:
    """Discharge curves and scaling rules of one cell chemistry.

    The curves are those of a cell charged to ``max_charge_voltage_v``.
    """

    name: str
    source: str
    nominal_voltage_v: float
    charge_voltage_v: float
    max_charge_voltage_v: float
    cutoff_voltage_v: float
    resistance_mohm_ah: float
    c_rate: float
    mass_coefficient_g: float
    mass_exponent: float
    dod: tuple[float, ...]
    ocv_v: tuple[float, ...]
    resistance_ratio: tuple[float, ...]

    def cell_resistance_ohm(self, capacity_ah: float) -> float:
        """Resistance of a cell at half its usable depth of discharge."""
        return self.resistance_mohm_ah / 1000.0 / capacity_ah

    def pack_mass_per_cell_kg(self, capacity_ah: float) -> float:
        """Mass of a pack for each of its cells; what it includes is in ``source``."""
        return self.mass_coefficient_g * capacity_ah**self.mass_exponent / 1000.0

    def _start(self, charge_voltage_v: float) -> float:
        """Depth of discharge at which a cell charged to ``charge_voltage_v`` begins."""
        if not self.nominal_voltage_v <= charge_voltage_v <= self.max_charge_voltage_v:
            raise ValueError(
                f"{self.name} charge voltage {charge_voltage_v:g} V is outside "
                f"{self.nominal_voltage_v:g} V to {self.max_charge_voltage_v:g} V."
            )
        rest_ocv_v = charge_voltage_v - (self.max_charge_voltage_v - self.ocv_v[0])
        return float(np.interp(rest_ocv_v, self.ocv_v[::-1], self.dod[::-1]))

    def charged_share(self, charge_voltage_v: float) -> float:
        """Share of its capacity that a cell charged to ``charge_voltage_v`` holds.

        The capacity is that of a cell charged to the chemistry's ``charge_voltage_v``,
        or to the given voltage where that is higher, as on a high-voltage cell's label.
        """
        left = 1.0 - self._start(charge_voltage_v)
        return min(left / (1.0 - self._start(self.charge_voltage_v)), 1.0)

    def usable_curves(self, charge_voltage_v: float) -> UsableCurves:
        """Return the curves of a cell charged to ``charge_voltage_v``.

        A lower charge voltage starts the discharge further down the same curve: where
        the open-circuit voltage is as far below it as the reference cell's is below
        ``max_charge_voltage_v``. It is at least the nominal voltage.
        """
        dod = np.asarray(self.dod)
        ocv = np.asarray(self.ocv_v)
        ratio = np.asarray(self.resistance_ratio)
        start = self._start(charge_voltage_v)

        full_dod = np.concatenate([[start], dod[dod > start]])
        usable_dod = (full_dod - start) / (1.0 - start)
        usable_ratio = np.interp(full_dod, dod, ratio)
        usable_ratio /= np.interp(0.5, usable_dod, usable_ratio)
        return UsableCurves(
            dod=tuple(usable_dod.tolist()),
            ocv_v=tuple(np.interp(full_dod, dod, ocv).tolist()),
            resistance_ratio=tuple(usable_ratio.tolist()),
        )

    def pack(
        self,
        *,
        series: int,
        parallel: int,
        cell_capacity_ah: float,
        charge_voltage_v: float | None = None,
        cell_resistance_ohm: float | None = None,
        c_rate: float | None = None,
        mass_kg: float | None = None,
    ) -> "BatteryPack":
        """Return a pack of ``series`` x ``parallel`` cells.

        A value that is not given follows from the chemistry and the capacity.
        """

        def value(given: float | None, typical: float) -> float:
            return typical if given is None else float(given)

        cell_mass_kg = self.pack_mass_per_cell_kg(cell_capacity_ah)
        return BatteryPack(
            chemistry=self,
            series=series,
            parallel=parallel,
            cell_capacity_ah=cell_capacity_ah,
            charge_voltage_v=value(charge_voltage_v, self.charge_voltage_v),
            cell_resistance_ohm=value(cell_resistance_ohm, self.cell_resistance_ohm(cell_capacity_ah)),
            c_rate=value(c_rate, self.c_rate),
            mass_kg=value(mass_kg, series * parallel * cell_mass_kg),
        )


@dataclass(frozen=True)
class BatteryPack:
    """Battery pack of ``series`` x ``parallel`` cells of one chemistry.

    ``charge_voltage_v`` is that of a cell, ``cell_resistance_ohm`` the resistance at half
    the usable depth of discharge and ``c_rate`` the continuous discharge rate.
    ``cell_capacity_ah`` is the capacity on the cell's label; charged to less, it holds
    ``charged_cell_capacity_ah``.
    """

    chemistry: CellChemistry
    series: int
    parallel: int
    cell_capacity_ah: float
    charge_voltage_v: float
    cell_resistance_ohm: float
    c_rate: float
    mass_kg: float

    @cached_property
    def curves(self) -> UsableCurves:
        """Cell curves from the pack's charge voltage."""
        return self.chemistry.usable_curves(self.charge_voltage_v)

    @property
    def capacity_ah(self) -> float:
        return self.cell_capacity_ah * self.parallel

    @cached_property
    def charged_cell_capacity_ah(self) -> float:
        """Charge that a cell holds at the pack's charge voltage."""
        return self.cell_capacity_ah * self.chemistry.charged_share(self.charge_voltage_v)

    @property
    def nominal_voltage_v(self) -> float:
        return self.chemistry.nominal_voltage_v * self.series

    @property
    def full_voltage_v(self) -> float:
        """Pack charge voltage."""
        return self.charge_voltage_v * self.series

    @property
    def cutoff_voltage_v(self) -> float:
        return self.chemistry.cutoff_voltage_v * self.series

    @property
    def resistance_ohm(self) -> float:
        """Pack resistance at half the usable depth of discharge."""
        return self.cell_resistance_ohm * self.series / self.parallel

    @property
    def max_current_a(self) -> float:
        """Continuous discharge current of the pack."""
        return self.c_rate * self.capacity_ah

    @property
    def energy_wh(self) -> float:
        """Open-circuit energy from full charge to empty."""
        return self.curves.mean_ocv_v * self.charged_cell_capacity_ah * self.parallel * self.series

    def rate_map(self) -> RateMapBattery:
        """Return the pack as the battery model of the solvers."""
        curves = self.curves
        return RateMapBattery(
            name=f"{self.chemistry.name} {self.cell_capacity_ah * 1000.0:.0f} mAh cell",
            source=self.chemistry.source,
            capacity_ah=self.charged_cell_capacity_ah,
            cutoff_voltage_v=self.chemistry.cutoff_voltage_v,
            charge_voltage_v=self.charge_voltage_v,
            max_current_a=self.c_rate * self.cell_capacity_ah,
            series=self.series,
            parallel=self.parallel,
            dod=curves.dod,
            ocv_v=curves.ocv_v,
            resistance_ohm=tuple(r * self.cell_resistance_ohm for r in curves.resistance_ratio),
        )


@lru_cache(maxsize=None)
def cell_chemistry(name: str) -> CellChemistry:
    """Return the chemistry called ``name``, one of ``CHEMISTRIES``."""
    if name not in _FILES:
        raise ValueError(f"Battery chemistry '{name}' is not supported; known are {', '.join(CHEMISTRIES)}.")
    data = json.loads((_DATA_DIR / _FILES[name]).read_text(encoding="utf-8"))
    curves = {key: tuple(float(v) for v in values) for key, values in data.pop("curves").items()}
    return CellChemistry(name=data.pop("chemistry"), **data, **curves)
