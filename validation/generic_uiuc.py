"""Accuracy of the generic propeller against UIUC wind-tunnel data.

For every two-bladed propeller of the UIUC Propeller Database that is not APC's, this
compares the measured thrust and power coefficients at the highest speed, from static to
the end of positive thrust, with a blade that is known only by the propeller's diameter and pitch.

Usage, from the repository root:

    PYTHONPATH=. python validation/generic_uiuc.py

Downloads go to validation/.cache (91 MB, not in the repository).
"""

from __future__ import annotations

import math
import re
import urllib.request
import zipfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

CACHE = Path(__file__).resolve().parent / ".cache"
URL = "https://m-selig.ae.illinois.edu/props/download/UIUC-propDB.zip"
USER_AGENT = "Mozilla/5.0 (X11; Linux x86_64) PyThrust-validation"
# APC's have a validation of their own; the others are folding, variable-pitch or unnamed.
LEFT_OUT = ("apc", "ef_", "kpf", "pl_", "vp_", "union")
RHO = 1.225
MIN_CT = 0.02
"""Points with less measured thrust are left out of relative errors."""

SIZE = re.compile(r"[a-z0-9]+_([\d.]+)x([\d.]+)(?=_)")


def size_in(text: str) -> float:
    """Inches in a file name, where 45 stands for 4.5."""
    return float(text) / (10.0 if "." not in text and float(text) > 24.0 else 1.0)


def cases() -> list[tuple]:
    """Name, diameter and pitch in inches, RPM and measured points of each propeller."""
    from pythrust.io import read_uiuc_performance

    archive = CACHE / "UIUC-propDB.zip"
    if not archive.exists():
        CACHE.mkdir(exist_ok=True)
        request = urllib.request.Request(URL, headers={"User-Agent": USER_AGENT})
        with urllib.request.urlopen(request, timeout=600) as response:
            archive.write_bytes(response.read())
    folder = CACHE / "UIUC-propDB"
    if not folder.exists():
        with zipfile.ZipFile(archive) as files:
            files.extractall(CACHE, [name for name in files.namelist() if re.search(r"/data/.*\.txt$", name)])

    static: dict[str, Path] = {}
    forward: dict[str, list[Path]] = {}
    for path in sorted(folder.glob("volume-*/data/*.txt")):
        size = SIZE.match(path.name)
        if size is None or path.name.startswith(LEFT_OUT) or re.search(r"_\db_|_geom", path.name):
            continue
        if "_static" in path.name:
            static[size[0]] = path
        else:
            forward.setdefault(size[0], []).append(path)
    result = []
    for name, paths in sorted(forward.items()):
        diameter_in, pitch_in = map(size_in, SIZE.match(f"{name}_").groups())
        table = read_uiuc_performance(diameter_in * 0.0254, static.get(name), paths)
        rpm = table.rpm_levels[-1]
        points = [(p.j, p.ct, p.cp) for p in table.data_by_rpm[rpm] if p.ct > MIN_CT and p.cp > 0.0]
        result.append((name, diameter_in, pitch_in, rpm, points))
    return result


def errors(case: tuple) -> tuple[float, float, float, float, float]:
    """Diameter, mean absolute thrust and power error, and mean thrust and power error."""
    from pythrust.propeller import BladeElementPropeller, generic_blade

    _name, diameter_in, pitch_in, rpm, points = case
    propeller = BladeElementPropeller(generic_blade(diameter_in * 0.0254, pitch_in * 0.0254))
    n, d = rpm / 60.0, propeller.diameter_m
    relative = []
    for j, ct, cp in points:
        thrust, torque = propeller.thrust_torque(RHO, j * n * d, rpm)
        force = RHO * n**2 * d**4
        relative.append((thrust / force / ct - 1.0, 2.0 * math.pi * torque / (force * d) / cp - 1.0))
    values = np.array(relative)
    return (diameter_in, *np.abs(values).mean(axis=0), *values.mean(axis=0))


def main() -> None:
    measured = cases()
    with ProcessPoolExecutor(4) as pool:
        result = np.array(list(pool.map(errors, measured, chunksize=8)))
    print("| Diameter | Propellers | Thrust: median | 90th percentile | bias | Power: median | 90th percentile | bias |")
    print("|---|---:|---:|---:|---:|---:|---:|---:|")
    for name, low, high in (("up to 5 in", 0.0, 5.0), ("7 in and larger", 5.0, math.inf)):
        rows = 100.0 * result[(result[:, 0] > low) & (result[:, 0] <= high)][:, 1:]
        cells = [str(len(rows))]
        for k in (0, 1):
            cells += [f"{np.median(rows[:, k]):.0f}%", f"{np.percentile(rows[:, k], 90):.0f}%"]
            cells.append(f"{np.median(rows[:, k + 2]):+.0f}%")
        print("| " + " | ".join([name, *cells]) + " |")


if __name__ == "__main__":
    main()
