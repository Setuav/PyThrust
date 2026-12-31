# Validation

Accuracy of PyThrust's propeller and motor models against measurements. The data is downloaded,
not kept in the repository.

## APC propellers against UIUC measurements

```bash
PYTHONPATH=. python validation/apc_uiuc.py   # downloads to validation/.cache, writes validation/results
PYTHONPATH=. python validation/report.py     # prints tables, writes docs/images/validation
```

`apc_uiuc.py` takes every APC propeller of the
[UIUC Propeller Database](https://m-selig.ae.illinois.edu/props/propDB.html) with static and
forward-flight measurements whose geometry file APC publishes, and compares the measured thrust
and power coefficients with:

- the blade-element model on APC's geometry with NeuralFoil polars, at n_crit 3, 5, 7 and 9;
- the same with a Mach-dependent table at n_crit 7 for comparison with the default;
- the same with the generic section of the QPROP user guide;
- APC's performance table.

n_crit is chosen on every third propeller of each family and the models are compared on the
rest. Finite predictions with zero or negative power count toward thrust and power errors.
Efficiency requires positive measured and predicted power. The operating-point comparison
uses a fixed motor and battery. Each model and the UIUC table solve for static conditions
and for J = 0.3 at their own equilibrium RPM. See [Validation](../docs/reference/validation.md).

## Motors known by their datasheet

```bash
PYTHONPATH=. python validation/motor_bench.py   # downloads to validation/.cache/motors, prints tables
```

`motor_bench.py` finds the two second-order terms of `MotorSpec.from_datasheet` from T-Motor's
bench tables of the motors in `motors.csv` and from wind-tunnel measurements of four KDE motors,
and prints their error. `motors.csv` holds the datasheet values and the page of each motor.

## Generic blade against UIUC measurements

```bash
PYTHONPATH=. python validation/generic_uiuc.py   # downloads to validation/.cache, prints the table
```

`generic_uiuc.py` compares `generic_blade` with the two-bladed propellers of the database that
are not APC's.
