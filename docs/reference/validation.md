# Validation

How close PyThrust's propeller models come to wind-tunnel measurements, for every APC propeller
that the [UIUC Propeller Database](https://m-selig.ae.illinois.edu/props/propDB.html) measured
and APC publishes a geometry file for: 75 propellers, 7 to 21 inches, in three families.

| Family | Propellers | Airfoils |
|---|---:|---|
| Thin Electric (E) | 34 | E63 at the root to APC12 (NACA 4412) |
| Sport | 30 | CLARK-Y |
| Slow Flyer (SF) | 11 | E63, or E63 to APC12 |

## Method

The following propeller models are compared with UIUC's static tests (thrust and power coefficients
against RPM) and forward-flight runs (against advance ratio, at a few RPM each):

- **Blade-element model, NeuralFoil polars**: APC's geometry file read with
  `read_apc_geometry(path, apc_airfoil_polars(n_crit))` with setuav-neuralfoil 0.4.10.1.
  At `n_crit=7` we also test `mach_dependent=True` on the same geometry.
- **Blade-element model, generic section**: the same geometry with the example section of the
  QPROP user guide on every station.
- **APC table**: APC's own performance file, read with `read_apc`. It is a computation, not a
  measurement.

`n_crit` was chosen on every third propeller of each family (26) and the models compared on the
other 49. The error of a propeller is the mean over its points; forward points with a measured
thrust coefficient below 0.02 are left out, where relative errors lose meaning.

## Coefficients

Mean absolute error per propeller, the 49 test propellers (efficiency in percentage points):

| Model | Static $C_T$ | Static $C_P$ | Forward $C_T$ | Forward $C_P$ | Forward efficiency |
|---|---:|---:|---:|---:|---:|
| Generic section | 9.6% | 14.3% | 20.0% | 16.7% | 4.7 |
| NeuralFoil, `n_crit` 5 | 8.0% | 15.6% | 12.9% | 11.2% | 6.1 |
| NeuralFoil, `n_crit` 7 | 9.4% | 13.6% | 12.7% | 11.7% | 5.5 |
| Mach table, `n_crit` 7 | 9.7% | 13.6% | 12.8% | 11.8% | 5.5 |
| APC table | 14.5% | 12.5% | 16.0% | 11.3% | 4.0 |

![Error per propeller](../images/validation/errors.png)

The calibration set selected `n_crit=5` (11.72% mean error across the four coefficients,
versus 11.83% at 7). The default remains 7. On the 49 test propellers at this setting,
the default and Mach tables cover the same 735 static and 4,612 forward points.
The mean of the four coefficient errors is 11.85% for the default and 11.99% for the
Mach table. At the operating points below, cruise thrust errors are 7.94% and 8.00%.

Both tables at 7 predict negative power for the APC 9×7.5 SF at 5610 RPM and
$J = 0.975$, where UIUC measured positive power. This point contributes to both
coefficient errors. Efficiency $\eta = J C_T/C_P$ requires positive measured and
predicted power, leaving 4,611 efficiency comparisons at 7 and 4,612 at 5.

## By family

Mean signed error by family on the same 49 test propellers:

| Family | Model | Static $C_T$ | Static $C_P$ | Forward $C_T$ | Forward $C_P$ |
|---|---|---:|---:|---:|---:|
| Thin Electric | NeuralFoil, `n_crit` 5 | −4.0% | −10.4% | −0.2% | −1.3% |
| | APC table | +2.8% | −7.0% | −1.3% | +1.9% |
| Sport | NeuralFoil, `n_crit` 5 | −1.4% | −21.7% | +3.3% | −12.3% |
| | APC table | +13.6% | −13.0% | +9.8% | +0.2% |
| Slow Flyer | NeuralFoil, `n_crit` 5 | +13.0% | +9.1% | −7.4% | −2.3% |
| | APC table | +19.5% | +13.7% | +15.0% | +13.9% |

![Bias by size and family](../images/validation/bias_by_size.png)

The largest family bias is static power on Sport propellers. The blade-element
model underpredicts it by 21.7% and the APC table by 13.0%.

## Operating points

For each propeller we use an 11.1 V battery at full throttle and set the motor's no-load speed
to 1.25 times the median static test RPM. We solve the UIUC table and each model at zero
airspeed and at $J = 0.3$. For cruise we update airspeed using $V = 0.3 D \, \mathrm{RPM}/60$
until the solved advance ratio is within $10^{-10}$ of 0.3. Each solution uses its own
diameter and equilibrium RPM, so the airspeeds can differ.

Mean absolute error against the operating point from the UIUC table, over the 49 test propellers:

| Model | Static current | Static thrust | Cruise current | Cruise thrust |
|---|---:|---:|---:|---:|
| Generic section | 8.9% | 7.9% | 9.4% | 9.8% |
| NeuralFoil, `n_crit` 5 | 13.0% | 7.9% | 7.8% | 8.0% |
| NeuralFoil, `n_crit` 7 | 11.2% | 7.5% | 7.4% | 7.9% |
| Mach table, `n_crit` 7 | 11.3% | 7.7% | 7.5% | 8.0% |
| APC table | 11.0% | 12.3% | 6.5% | 11.6% |

![Operating points](../images/validation/operating_points.png)

The motor holds the RPM within 0.3%, so the power error shows in the current and the thrust error
in the thrust, each somewhat smaller than in the coefficients.

## Generic Blade

[`generic_blade`](blade_element_propeller.md#generic-blade) knows only a propeller's diameter
and pitch. Against the two-bladed propellers of the UIUC database that are not APC's, over the
measured points of the highest speed, the error of a propeller is:

| Diameter | Propellers | Thrust: median | 90th percentile | bias | Power: median | 90th percentile | bias |
|---|---:|---:|---:|---:|---:|---:|---:|
| up to 5 in | 24 | 39% | 60% | -39% | 29% | 50% | -26% |
| 7 in and larger | 125 | 15% | 30% | 0% | 12% | 33% | -6% |

The database has none between 5 and 7 inches. Folding and variable-pitch propellers are
left out, and those of three and four blades were not compared. The bias is the median of the
propellers' signed errors.

## Range

The measurements cover APC propellers of 7 to 21 inches, mostly below 8000 RPM.
These tests establish accuracy at the measured speeds. High tip Mach numbers require
separate validation.

## Reproducing

```bash
PYTHONPATH=. python validation/apc_uiuc.py   # downloads into validation/.cache
PYTHONPATH=. python validation/report.py     # tables, and the figures on this page
PYTHONPATH=. python validation/generic_uiuc.py   # the table of the generic blade
```

The data is downloaded from UIUC and APC on the first run and not kept in the repository.
