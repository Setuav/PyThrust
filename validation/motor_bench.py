"""Accuracy of motors known only by their datasheet, against bench and wind-tunnel measurements.

A datasheet gives Kv, the winding resistance, the no-load current and the largest current. This
script finds the two second-order terms of ``MotorSpec.from_datasheet`` and their error from:

- T-Motor's published bench tables of the motors in motors.csv: voltage, battery current, RPM and
  torque. The electrical power includes the loss of the speed controller.
- the wind-tunnel measurements of four KDE motors by Saemi, Whitson and Benedict (2024),
  https://doi.org/10.3390/aerospace11050401, with the power measured between the speed controller
  and the motor.

The throttle of a bench table is the command to the speed controller, which is not the fraction of
time it connects the battery. So only two quantities are compared: the electrical power at the
measured RPM and torque, and at full throttle the voltage.

Usage, from the repository root:

    PYTHONPATH=. python validation/motor_bench.py

Downloads go to validation/.cache (not in the repository).
"""

from __future__ import annotations

import csv
import html
import io
import math
import re
import urllib.request
import zipfile
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np

from pythrust.battery import FixedVoltageBattery
from pythrust.motor import MotorSpec
from pythrust.propulsion import PropulsionSolver, SystemSpec

ROOT = Path(__file__).resolve().parent
CACHE = ROOT / ".cache" / "motors"
USER_AGENT = "Mozilla/5.0 (X11; Linux x86_64) PyThrust-validation"
KDE_DATA = "https://api.figshare.com/v2/file/download/45770139"
KDE_MOTORS = {
    2: ("KDE4215XF-465", 465.0, 0.052, 0.7, 62.0),
    3: ("KDE5215XF-330", 330.0, 0.044, 0.7, 62.0),
    4: ("KDE3510XF-475", 475.0, 0.105, 0.2, 30.0),
    5: ("KDE3520XF-400", 400.0, 0.078, 0.3, 45.0),
}
"""Number in the data set: name, Kv, resistance, no-load current and largest current of KDE's datasheet."""


@dataclass(frozen=True)
class Bench:
    """Measurements of one motor and its datasheet."""

    name: str
    group: str
    motor: MotorSpec
    rpm: np.ndarray
    torque_nm: np.ndarray
    power_w: np.ndarray
    full_voltage_v: np.ndarray
    """Voltage where the throttle is 100 %, NaN elsewhere."""


def fetch(url: str, path: Path) -> bytes:
    if not path.exists():
        path.parent.mkdir(parents=True, exist_ok=True)
        request = urllib.request.Request(url, headers={"User-Agent": USER_AGENT})
        with urllib.request.urlopen(request, timeout=60) as response:
            path.write_bytes(response.read())
    return path.read_bytes()


def bench_rows(page: str) -> dict[int, list[tuple[float, float, float, float, float]]]:
    """Throttle, voltage, power, RPM and torque of each Kv on a product page of T-Motor."""
    text = html.unescape(re.sub(r"<[^>]*>", "|", page))
    text = re.sub(r"[\s|]+", "|", text)
    text = text[max(text.find("Torque"), 0) :]
    default = re.search(r"KV\|?(\d+)", text)
    kv = int(default[1]) if default else 0
    rows: dict[int, list[tuple[float, float, float, float, float]]] = {}
    for match in re.finditer(r"(?<=\|)KV\|?(\d+)(?=\|)|(?<=\|)(\d+)%((?:\|[\d.]+){7})", text):
        if match[1]:
            kv = int(match[1])
            continue
        a = [float(value) for value in match[3][1:].split("|")]
        # Two layouts: V, A, W, RPM, torque and V, thrust, torque, A, RPM, W.
        for current_a, power_w, rpm, torque_nm in ((a[1], a[2], a[3], a[4]), (a[3], a[5], a[4], a[2])):
            if power_w > 0.0 and abs(a[0] * current_a / power_w - 1.0) < 0.05 and torque_nm < rpm:
                rows.setdefault(kv, []).append((int(match[2]) / 100.0, a[0], a[0] * current_a, rpm, torque_nm))
    return rows


def t_motor() -> list[Bench]:
    benches = []
    with open(ROOT / "motors.csv", newline="") as file:
        motors = list(csv.DictReader(file))
    urls = sorted({row["page"] for row in motors})
    with ThreadPoolExecutor(4) as pool:
        texts = pool.map(lambda url: fetch(url, CACHE / url.rsplit("/", 1)[1]).decode(errors="ignore"), urls)
        pages = {url: bench_rows(text) for url, text in zip(urls, texts)}
    for row in motors:
        throttle, voltage_v, power_w, rpm, torque_nm = np.array(pages[row["page"]][int(row["kv_rpm_per_v"])]).T
        datasheet = [float(row[key]) for key in list(row)[1:5]]
        group = "MN" if row["model"].startswith("MN") else "AT2" if row["model"].startswith("AT2") else "AT3 to AT8"
        full_v = np.where(throttle == 1.0, voltage_v, math.nan)
        name = f"{row['model']} KV{row['kv_rpm_per_v']}"
        benches.append(Bench(name, group, MotorSpec(*datasheet), rpm, torque_nm, power_w, full_v))
    return benches


def kde() -> list[Bench]:
    data = zipfile.ZipFile(io.BytesIO(fetch(KDE_DATA, CACHE / "kde.zip")))
    benches = []
    for number, (name, *datasheet) in KDE_MOTORS.items():
        files = sorted(entry for entry in data.namelist() if f"Motor {number}/wtSummary" in entry)
        # The last row of each file is the state with a steady temperature.
        steady = np.array([np.loadtxt(io.BytesIO(data.read(entry)))[-1] for entry in files])
        rpm, torque_nm, power_w = steady[:, 1], steady[:, 3] / 1000.0, steady[:, 6]
        benches.append(Bench(name, "KDE", MotorSpec(*datasheet), rpm, torque_nm, power_w, np.full(len(rpm), math.nan)))
    return benches


def motor_state(bench: Bench) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Motor current, back-EMF and resistive drop of the first-order model."""
    motor = bench.motor
    current_a = bench.torque_nm * motor.kv_rpm_per_v * math.pi / 30.0 + motor.no_load_current_a
    return current_a, bench.rpm / motor.kv_rpm_per_v, current_a * motor.resistance_ohm


def equations(bench: Bench) -> tuple[np.ndarray, np.ndarray]:
    """Least-squares rows for the two terms, relative to the measurement; every motor counts the same."""
    current_a, back_v, drop_v = motor_state(bench)
    terms = np.column_stack([back_v, drop_v * (current_a / bench.motor.current_max_a) ** 2])
    full = np.isfinite(bench.full_voltage_v)
    parts = []
    for voltage_v, rows in ((bench.power_w / current_a, np.ones_like(full)), (bench.full_voltage_v, full)):
        if rows.any():
            v = voltage_v[rows]
            weight = 1.0 / (v * math.sqrt(rows.sum()))
            parts.append((terms[rows] * weight[:, None], (v - back_v[rows] - drop_v[rows]) * weight))
    return np.vstack([a for a, _ in parts]), np.concatenate([b for _, b in parts])


def fit(benches: list[Bench]) -> np.ndarray:
    """KQ / KV - 1, and R2 Imax^2 / R0."""
    rows = [equations(bench) for bench in benches]
    return np.linalg.lstsq(np.vstack([a for a, _ in rows]), np.concatenate([b for _, b in rows]), rcond=None)[0]


def errors(bench: Bench, terms: np.ndarray) -> tuple[float, float, float]:
    """Mean and mean absolute error of the power, and mean error of the full-throttle voltage, in %."""
    current_a, back_v, drop_v = motor_state(bench)
    voltage_v = back_v * (1.0 + terms[0]) + drop_v * (1.0 + terms[1] * (current_a / bench.motor.current_max_a) ** 2)
    power = 100.0 * (voltage_v * current_a / bench.power_w - 1.0)
    full = np.isfinite(bench.full_voltage_v)
    voltage = 100.0 * (voltage_v[full] / bench.full_voltage_v[full] - 1.0).mean() if full.any() else math.nan
    return power.mean(), np.abs(power).mean(), voltage


class MeasuredLoad:
    """A propeller with the torque of one measurement, rising with the square of the RPM."""

    diameter_m = 1.0
    max_advance_ratio = 1.0

    def __init__(self, rpm: float, torque_nm: float) -> None:
        self.torque_per_rpm2 = torque_nm / rpm**2

    def thrust_torque(self, rho: float, airspeed_mps: float, rpm: float) -> tuple[float, float]:
        torque_nm = self.torque_per_rpm2 * rpm**2
        return torque_nm, torque_nm


def full_throttle_thrust_error(bench: Bench, motor: MotorSpec) -> float:
    """Error of the solved full-throttle thrust in %, mean over the propellers of the bench table."""
    found = []
    motor = replace(motor, current_max_a=math.inf)
    for row in np.flatnonzero(np.isfinite(bench.full_voltage_v)):
        point = PropulsionSolver().solve_operating_point(
            motor=motor,
            battery=FixedVoltageBattery(voltage_v=bench.full_voltage_v[row]),
            system=SystemSpec(),
            propeller=MeasuredLoad(bench.rpm[row], bench.torque_nm[row]),
            rho=1.225,
            airspeed_mps=0.0,
            throttle=1.0,
        )
        found.append(100.0 * ((point.rpm / bench.rpm[row]) ** 2 - 1.0))
    return float(np.mean(found))


def main() -> None:
    benches = t_motor() + kde()
    terms = fit(benches)
    draws = np.random.default_rng(0).integers(len(benches), size=(400, len(benches)))
    low, high = np.percentile([fit([benches[i] for i in draw]) for draw in draws], [5.0, 95.0], axis=0)
    print(f"{len(benches)} motors, {sum(len(bench.rpm) for bench in benches)} points")
    print(f"KQ / KV        {1 + terms[0]:.3f}   90 % interval {1 + low[0]:.3f} to {1 + high[0]:.3f}")
    print(f"R2 Imax^2 / R0 {terms[1]:.3f}   90 % interval {low[1]:.3f} to {high[1]:.3f}")

    print("\nMean over the motors, in %; each group with the terms found from the other groups")
    print("| Motors | | Power, first order | Power, second order | Voltage, first order | Voltage, second order |")
    print("|---|---:|---:|---:|---:|---:|")
    everything = []
    for group in dict.fromkeys(bench.group for bench in benches):
        members = [bench for bench in benches if bench.group == group]
        found = fit([bench for bench in benches if bench.group != group])
        table = np.array([errors(bench, np.zeros(2)) + errors(bench, found) for bench in members])
        everything.append(table)
        print(f"| {group} | {len(members)} | {row_text(table)} |")
    table = np.vstack(everything)
    print(f"| All | {len(table)} | {row_text(table)} |")
    print(f"Largest mean absolute power error of a motor: {table[:, 4].max():.0f} %")

    print("\nThrust at full throttle with the same propeller, solved, mean over the bench-tested motors, in %")
    tested = [bench for bench in benches if np.isfinite(bench.full_voltage_v).any()]
    for title, build in (("first order", MotorSpec), ("MotorSpec.from_datasheet", MotorSpec.from_datasheet)):
        found = []
        for bench in tested:
            m = bench.motor
            motor = build(m.kv_rpm_per_v, m.resistance_ohm, m.no_load_current_a, m.current_max_a)
            found.append(full_throttle_thrust_error(bench, motor))
        print(f"{title:25s} mean {np.mean(found):+.1f}, mean absolute {np.mean(np.abs(found)):.1f}")


def row_text(table: np.ndarray) -> str:
    """Mean absolute errors of both models: power, then full-throttle voltage."""
    if np.isnan(table[:, 2]).all():
        voltages = ("", "")
    else:
        voltages = tuple(f"{np.nanmean(np.abs(table[:, column])):.1f}" for column in (2, 5))
    return " | ".join((f"{table[:, 1].mean():.1f}", f"{table[:, 4].mean():.1f}", *voltages))


if __name__ == "__main__":
    main()
