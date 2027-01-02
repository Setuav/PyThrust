# Battery Model

PyThrust supports a fixed-voltage battery model and a lightweight rate-map
battery model. The fixed-voltage path is useful for quick propulsion sizing,
but it hides two effects that matter for electric aircraft performance studies:

- The terminal voltage drops with load.
- The usable energy depends on discharge rate and state of charge.

This page defines the rate-map model now implemented in PyThrust. The model is
inspired by Robert A. McDonald's
`bat-perf` model and the paper "Battery Knockdown Factors for Conceptual
Design".

!!! abstract "Model scope"
    PyThrust uses a compact equivalent-circuit battery model for sizing and optimization. It is intended to capture voltage sag and usable energy trends without introducing electrochemical simulation inputs.

## Goals

The model is intended to:

- Stay fast enough for sizing sweeps, optimizers, and OpenMDAO workflows.
- Use manufacturer-accessible data such as capacity, voltage limits, current
  limits, discharge curves, and C-rate maps.
- Support point-performance analysis at a specified state of charge.
- Support mission integration by advancing battery state through time.
- Preserve a simple fixed-voltage battery path for examples and low-fidelity
  studies.

The model does not try to replace electrochemical simulation tools. PyThrust
does not need electrode-level parameters, diffusion constants, thermal cell
models, or PyBaMM-style electrochemistry for this feature.

## Core Equations

The paper treats battery state with two governing equations: conservation of
charge and an algebraic terminal-voltage equation.

Depth of discharge is:

$$
x = 1 - z
$$

where $z$ is state of charge. With discharge current $I$ taken as positive,
charge conservation is:

$$
\frac{dx}{dt} = \frac{I}{Q}
$$

where $Q$ is rated cell capacity in ampere-seconds.

The static equivalent circuit is an open-circuit voltage source in series with
an internal resistance:

$$
V(x, I) = OCV(x) - R(x)I
$$

where:

- $V$ is terminal cell voltage.
- $OCV(x)$ is open-circuit cell voltage as a function of depth of discharge.
- $R(x)$ is effective cell resistance as a function of depth of discharge.
- $I$ is cell current, positive during discharge.

For a pack with cells in series and parallel:

$$
V_{pack} = N_s V_{cell}
$$

$$
I_{cell} = \frac{I_{pack}}{N_p}
$$

$$
Q_{pack} = N_p Q_{cell}
$$

## bat-perf Mapping

The `bat-perf` MATLAB model uses the same core variables:

| PyThrust concept | bat-perf name | Meaning |
|---|---|---|
| `dod` | `dod` | Depth of discharge, from 0 to 1 |
| `capacity_as` | `Qmax` | Cell capacity in ampere-seconds |
| `rated_current_a` | `irated` | 1C current |
| `ocv(dod)` | `OCVfun(dod)` | Open-circuit cell voltage |
| `resistance(dod)` | `Rssfun(dod)` | Steady-state internal resistance |
| `cutoff_voltage_v` | `Vcutoff` | Minimum terminal cell voltage |
| `charge_voltage_v` | `Vcharge` | Maximum terminal cell voltage |
| `resistance_factor` | `kR_parm` | Resistance growth (power fade) factor |
| `capacity_factor` | `kQ_parm` | Capacity fade factor |

The most important point-state functions are:

| Mode | bat-perf function | Equation |
|---|---|---|
| Specified current | `cellStateI` | $V = OCV - RI$ |
| Specified C-rate | `cellStateC` | $I = C Q_{Ah}$, then $V = OCV - RI$ |
| Specified voltage | `cellStateV` | $I = (OCV - V) / R$ |
| Specified power | `cellStateP` | solve $P = I(OCV - RI)$ |
| Specified load resistance | `cellStateR` | $I = OCV / (R + R_{load})$ |
| Specified internal loss | `cellStatePloss` | solve $P_{loss} = I^2R$ |

For specified power, the current is obtained from the quadratic:

$$
RI^2 - OCV I + P = 0
$$

using the lower-current discharge root:

$$
I = \frac{OCV - \sqrt{OCV^2 - 4RP}}{2R}
$$

The maximum deliverable power at a given DOD occurs when the discriminant is
zero:

$$
P_{max}(x) = \frac{OCV(x)^2}{4R(x)}
$$

The implementation reports infeasible states when requested power exceeds this
limit, when current exceeds the configured limit, or when terminal voltage falls
below cutoff.

## Ageing

Pack ageing is described by two factors applied to the cell curves, as in
`bat-perf`:

$$
R(x) = k_R \, R_{data}(x)
$$

$$
Q = k_Q \, Q_{rated}
$$

`resistance_factor` ($k_R$) models power fade and `capacity_factor` ($k_Q$)
models capacity fade. Both default to 1 for a new pack. The 1C current and
reported C-rates stay based on the rated capacity.

```python
battery = RateMapBattery.from_json(
    cell_path,
    series=4,
    parallel=2,
    resistance_factor=1.3,
    capacity_factor=0.85,
)
```

## Integration Modes

`RateMapBattery` can integrate battery state through time or to a target depth
of discharge. All integration methods return `BatteryIntegrationResult`, which
contains the final state, sampled histories, delivered energy, consumed charge,
feasibility, and stop reason.

| PyThrust method | bat-perf analogue | Load held constant |
|---|---|---|
| `integrate_current(...)` | `cellIntIt` | Pack current |
| `integrate_c_rate(...)` | `cellIntCt` | Cell C-rate |
| `integrate_power(...)` | `cellIntPt` | Pack terminal power |
| `integrate_voltage(...)` | `cellIntVt` | Pack terminal voltage |
| `integrate_load_resistance(...)` | `cellIntRt` | Pack load resistance |
| `integrate_power_loss(...)` | `cellIntPlosst` | Pack internal loss power |

The target-DOD variants stop at a requested final DOD instead of a requested
duration:

| PyThrust method | bat-perf analogue |
|---|---|
| `integrate_current_to_dod(...)` | `cellIntIdod` |
| `integrate_c_rate_to_dod(...)` | `cellIntCdod` |
| `integrate_power_to_dod(...)` | `cellIntPdod` |
| `integrate_voltage_to_dod(...)` | `cellIntVdod` |
| `integrate_load_resistance_to_dod(...)` | `cellIntRdod` |
| `integrate_power_loss_to_dod(...)` | `cellIntPlossdod` |

Additional helpers cover inverse and segmented calculations:

| Method | Purpose |
|---|---|
| `dod_at_voltage_power(...)` | Find the DOD where a requested voltage and power coincide |
| `dod_at_power_voltage(...)` | Equivalent solve from the constant-power state equation |
| `integrate_power_profile(...)` | Integrate consecutive constant-power mission segments |

### Reverse integration

Every time-domain integrator and `integrate_power_profile(...)` accept
`reverse=True`, the analogue of `bat-perf`'s `rev = -1`. The given state is the
state at the end of the interval and the pack is integrated backward from it,
so a mission can be planned from a required landing reserve:

```python
landing = BatteryState(soc=0.2)
mission = battery.integrate_power_profile(
    state=landing,
    power_w=[400.0, 180.0, 250.0],
    durations_s=[60.0, 1200.0, 120.0],
    reverse=True,
)
print(mission.initial_state.soc)  # charge needed at take-off
```

Histories always run forward in time: `final_state` is the given state and
`initial_state` is the state the interval starts from. A reverse integration that
would need more than a full charge stops with `stop_reason == "dod_limit"`.

!!! note "Numerical method"
    Time and target-DOD integrations use SciPy's adaptive `solve_ivp`
    integrator with `max_step_s` as the maximum time step for time-domain
    solves. Stop events detect current limits, voltage limits, cutoff voltage,
    and DOD exhaustion. This is closer to the `ode45` workflow used by
    `bat-perf` than fixed-step Coulomb counting.

Example:

```python
from pythrust import dataset_dir
from pythrust.battery import BatteryState, RateMapBattery

battery = RateMapBattery.from_json(
    dataset_dir() / "batteries" / "example_liion_cell.json",
    series=4,
    parallel=2,
)
state = BatteryState(soc=1.0)

result = battery.integrate_power(
    state=state,
    power_w=180.0,
    dt_s=300.0,
    max_step_s=1.0,
)

print(result.delivered_energy_wh)
print(result.final_state.dod)
print(result.stop_reason)
```

## Python API

`pythrust.battery` exposes:

| Class | Purpose |
|---|---|
| `FixedVoltageBattery` | Fixed pack-voltage model with scalar discharge efficiency |
| `RateMapBattery` | Equivalent-circuit model using cell OCV and resistance curves |
| `CellChemistry` / `BatteryPack` | Pack of cells given by their chemistry and capacity; `rate_map()` gives its `RateMapBattery` |
| `BatteryState` | State of charge/depth of discharge passed to dynamic battery models |
| `BatteryPoint` | Evaluated terminal voltage, current, power, C-rate, efficiency, and feasibility |
| `BatteryNetwork` | Rate-map packs wired as parallel strings of series-connected packs |
| `NetworkState` / `NetworkPoint` | Per-pack states and the network's terminal and per-pack electrical state |

`Battery` is the union of the two models and is the battery type accepted by
`PropulsionSolver`.

Use explicit names for the two battery fidelities:

=== "Fixed voltage"

    ```python
    from pythrust.battery import FixedVoltageBattery

    battery = FixedVoltageBattery(voltage_v=14.8)
    ```

=== "Rate map"

    ```python
    from pythrust import dataset_dir
    from pythrust.battery import BatteryState, RateMapBattery

    state = BatteryState(soc=1.0)
    battery = RateMapBattery.from_json(
        dataset_dir() / "batteries" / "example_liion_cell.json",
        series=4,
        parallel=2,
    )
    ```

!!! tip "Choosing a battery model"
    Use `FixedVoltageBattery` for early propulsion sizing and simple examples. Use `RateMapBattery` when load-dependent voltage, C-rate limits, or state of charge affect the result.

The common battery behavior is intentionally small:

```python
voltage = battery.terminal_voltage(current_a=current, state=state)
power = battery.terminal_power(current_a=current, state=state)
```

`RateMapBattery` also supports state advancement and endurance integration:

```python
next_state = battery.step_power(power_w=power, dt_s=dt, state=state)
result = battery.integrate_power(state=state, power_w=power, dt_s=dt)
```

For the fixed-voltage model, `terminal_voltage` returns the configured voltage.
For the rate-map model, it evaluates the cell/pack equivalent circuit.

Main `RateMapBattery` point-state helpers:

| Method | Description |
|---|---|
| `state_at_current(state, current_a)` | Evaluate voltage, power, C-rate, efficiency, and feasibility at pack current |
| `state_at_c_rate(state, c_rate)` | Evaluate the state at cell C-rate |
| `state_at_voltage(state, voltage_v)` | Evaluate current required to hold pack terminal voltage |
| `state_at_power(state, power_w)` | Evaluate current and voltage at pack terminal power |
| `state_at_load_resistance(state, resistance_ohm)` | Evaluate a resistive load |
| `state_at_power_loss(state, power_loss_w)` | Evaluate a requested pack internal loss power |

## Dataset Shape

The JSON dataset describes one cell. Pack topology is passed when loading the
dataset:

```json
{
  "name": "Example Li-ion Cell",
  "source": "Synthetic example data for PyThrust tests and examples",
  "cell": {
    "capacity_ah": 4.2,
    "cutoff_voltage_v": 2.5,
    "charge_voltage_v": 4.2,
    "max_current_a": 20.0
  },
  "curves": {
    "dod": [0.0, 0.1, 0.2, 0.4, 0.6, 0.8, 1.0],
    "ocv_v": [4.20, 4.08, 3.98, 3.83, 3.70, 3.48, 3.20],
    "resistance_ohm": [0.020, 0.021, 0.022, 0.026, 0.031, 0.039, 0.055]
  }
}
```

```python
battery = RateMapBattery.from_json(cell_path, series=4, parallel=2)
```

`pythrust.dataset_dir()` holds the example cell
`batteries/example_liion_cell.json`.

The current implementation interpolates `OCV(dod)` and `R(dod)` directly.
Manufacturer discharge curves are usually terminal voltage under load, so real
datasets should document how `OCV(dod)` and `R(dod)` were derived.

## Packs From a Chemistry

Without a dataset of the cell, `cell_chemistry` gives a pack from its chemistry,
`"LiPo"` or `"Li-Ion"`, and the capacity of a cell:

```python
from pythrust.battery import BatteryState, cell_chemistry

pack = cell_chemistry("LiPo").pack(series=6, parallel=1, cell_capacity_ah=5.0)
pack.mass_kg, pack.energy_wh, pack.max_current_a

battery = pack.rate_map()  # a RateMapBattery for the solvers
```

A chemistry holds the curves of one measured reference cell. The other
properties of a cell follow from its capacity $Q$:

$$
R = \frac{r}{Q}, \qquad I_{max} = C\,Q, \qquad m = a\,Q^{\,b}
$$

where $R$ is the resistance at half the usable depth of discharge, $I_{max}$ the
continuous current and $m$ the pack mass per cell. The resistance is inversely
proportional to the capacity because it falls with the electrode area while the
capacity grows with it.

| | LiPo | Li-Ion |
|---|---|---|
| Curves from | Melasta SLPBA842124HV, charged to 4.35 V [1] | Molicel INR-21700-P42A, as fitted in `bat-perf` [2] |
| Nominal, charge, cutoff voltage | 3.7, 4.2, 3.0 V | 3.6, 4.2, 2.5 V |
| $r$ | 25.0 mΩ Ah | 55.2 mΩ Ah |
| $C$ | 15.0 | 10.7 |
| $m$ in g, $Q$ in Ah | $28.76\,Q^{0.859}$, wiring and packaging included | $16.67\,Q$, the cell alone |

`pack(...)` takes `charge_voltage_v`, `cell_resistance_ohm`, `c_rate` and
`mass_kg` for a pack whose values are known; what is not given follows the table.
A lower charge voltage starts the discharge further down the same curve, and the
pack then holds only the charge that is left from there: `charged_cell_capacity_ah`
instead of `cell_capacity_ah`. The capacity to give is the one on the cell's label, for
the charge voltage in the table or a higher one of the cell.

!!! warning "Typical values"
    These are the values of one cell of each chemistry and, for the LiPo mass, a
    fit to 26 packs with an rms error of 6 %. High-rate packs have a lower
    resistance and a higher current than the table gives; use the values of the
    pack where you have them.

1. S. Clark, J. C. Guldahl, J. R. Tolchard, SINTEF, 2025, [doi:10.5281/zenodo.15077312](https://doi.org/10.5281/zenodo.15077312), CC BY 4.0
2. R. A. McDonald, [bat-perf](https://github.com/ramcdona/bat-perf)

## Solver Integration

The propulsion solver starts from the PWM voltage relation:

$$
V_{applied} = throttle \times V_{pack}
$$

For a rate-map battery, `V_pack` depends on current and state:

$$
V_{applied} = throttle \times V_{pack}(x, throttle \times I)
$$

The root equation therefore becomes:

$$
F(RPM) =
V_{back}(RPM)
+ I(RPM)R_{motor}
+ I(RPM)R_{system}
- throttle \left(V_{pack}(x, throttle \times I(RPM)) - throttle \times I(RPM) R_{supply}\right)
$$

where `R_supply` is the resistance of the wires between the battery and the ESC.

This keeps the propeller/motor equilibrium as a one-dimensional root solve
because current remains a function of RPM through the propeller torque demand.

For mission simulation, evaluate each segment with the current state, compute
pack current/power, then advance DOD:

$$
x_{next} = x + \frac{I_{cell}}{Q_{cell}} \Delta t
$$

## Battery Networks

`BatteryNetwork` wires several rate-map packs as parallel strings of
series-connected packs. Each pack keeps its own state of charge, so a network
state is a `NetworkState` with one `BatteryState` per pack, in
`BatteryNetwork.packs` order.

At a state, string $s$ is a Thevenin source whose open-circuit voltage and
resistance are the sums over its packs:

$$
V_{oc,s} = \sum_{k \in s} N_{s,k} V_{oc,k}(x_k), \qquad
R_s = \sum_{k \in s} \left(\frac{N_{s,k}}{N_{p,k}} R_k(x_k) + R_{\text{lead},k}\right)
$$

$R_{\text{lead},k}$ is the resistance of the pack's own wires, 0 unless given. The terminals
of the network are behind them.

The strings share the terminal voltage, so the network is again a Thevenin
source:

$$
R = \Big(\sum_s \frac{1}{R_s}\Big)^{-1}, \qquad
V_{oc} = R \sum_s \frac{V_{oc,s}}{R_s}, \qquad
V = V_{oc} - R\,I
$$

and string $s$ carries $I_s = (V_{oc,s} - V)/R_s$. Strings at different states
of charge share the load unevenly, and at rest the fuller string charges the
emptier one. `NetworkPoint.charged_packs` tells which packs take current; how much
they may take is not part of the model, and packs of a low resistance at different
states of charge exceed what is safe. Parallel strings must have matching charge and cut-off voltages.

```python
from pythrust.battery import BatteryNetwork

network = BatteryNetwork.parallel(pack_a, pack_b)  # or .series(...), .single(...)
state = network.full_state()
point = network.state_at_power(state, power_w=400.0)
run = network.integrate_power_to_soc(state, power_w=400.0, final_soc=0.2)
```

`integrate_power_to_soc` drains every pack with its own share of the current
and stops when the first pack reaches `final_soc`, a pack reaches its cut-off
voltage or current limit, or the network can no longer deliver the power.

### Battery wires

The wires of a pack carry its whole current, also when several speed controllers or a 4-in-1
controller share them. `lead_resistance_ohm` has their resistance, there and back, for each
pack in `BatteryNetwork.packs` order:

```python
from pythrust.battery import BatteryNetwork
from pythrust.propulsion import wire_resistance_ohm

lead_ohm = wire_resistance_ohm(length_m=2 * 0.3, area_m2=3.3e-6)
network = BatteryNetwork(((pack,),), lead_resistance_ohm=(lead_ohm,))
```

The packs give `NetworkPoint.power_w` and, on top of it, `lead_loss_w`. The wires that only
one controller has are the `supply_resistance_ohm` of its
[`SystemSpec`](propulsion_solver.md).

## Feature Summary

The battery package provides:

- `pythrust.battery.FixedVoltageBattery`
- `pythrust.battery.RateMapBattery`
- `pythrust.battery.BatteryState` and `BatteryPoint`
- `pythrust.battery.BatteryNetwork` for packs in series and parallel
- JSON cell datasets with explicit series and parallel counts at load time
- Solver integration through `solve_operating_point(..., battery_state=...)`
- `OperatingPoint` battery outputs for voltage, current, C-rate, and efficiency
- SciPy-based integration for current, C-rate, power, voltage, resistance, and
  internal power-loss modes
- Target-DOD integration, energy knockdown helpers, and power-profile
  integration
- A runnable rate-map mission example

## References

- Robert A. McDonald, "Battery Knockdown Factors for Conceptual Design",
  AIAA Aviation Forum, 2024, DOI: `10.2514/6.2024-3903`.
- `ramcdona/bat-perf`: <https://github.com/ramcdona/bat-perf>
