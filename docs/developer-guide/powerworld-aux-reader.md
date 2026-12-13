# PowerWorld AUX static network reader

GridDyn accepts `.aux` through `loadFile` and `loadAux`, using the same
`BasicReaderInfo` interface as the RAW reader. It reads PowerWorld `DATA
(Object, [fields])` sections and the compact `Object (fields)` form. Fields
are selected by name, so their order and the presence of unrelated fields do
not affect the network mapping. Large files are scanned in three streaming
network passes: metadata, buses, then equipment. Optimization simulations make
one additional pass for generator costs.

## Loading an AUX network

The C++ `loadFile` overloads select `loadAux` for `.aux` paths, ignoring
extension case. An explicit format is useful for a file without that suffix;
either `"aux"` or `".aux"` is accepted. Direct `loadAux` calls take a
`CoreObject*` and optional `BasicReaderInfo` settings, including base power,
name prefix, and the power-flow-only flag.

```cpp
griddyn::loadFile(simulation.get(), "network.AUX");
griddyn::loadFile(simulation.get(), "network.data", nullptr, "aux");
```

The Python `griddyn.load(path)` and `Simulation.load(path)` methods use the
same extension dispatch. They also accept `format="aux"` for an explicit
format:

```python
import griddyn as gd

sim = gd.load("network.aux")
sim.power_flow.run()
```

An AUX file containing network data can create a standalone power-flow model.
An AUX file can also supplement a simulation already loaded from another
format; existing buses and generators are matched by their user IDs and names
where available. Load the base network first in that case.

For case hierarchy and geography, C++ callers can separately read
`AuxCaseMetadata` without changing the simulation:

```cpp
auto metadata = griddyn::readAuxCaseMetadata("network.aux");
auto substation = metadata.mSubstations.at(20);
auto bus = metadata.mBuses.at(101);
```

The metadata result includes named owners, zones, balancing authorities,
substations, and superareas. It also gives each bus's area, zone, owner,
substation, and balancing authority numbers, plus available coordinates.
Repeated `Bus` sections update only the fields they supply. These records are
read-only metadata; GridDyn does not model their control or reporting behavior.

## Power flow solution options

GridDyn reads these settings from `Sim_Solution_Options_Value` in either AUX
table form. The reader accepts `Option, Value` and `VariableName, ValueField`.
An omitted option, a blank value, or `Default` leaves the simulation setting
as it was. Explicit `YES` and `NO` apply to the simulation being loaded.

| AUX option         | Effect of `NO`                                              | GridDyn flag                   |
| ------------------ | ----------------------------------------------------------- | ------------------------------ |
| `DynAssignSlack`   | Require an existing angle reference for each solved island  | `no_auto_slack_bus`            |
| `ChkShunts`        | Hold switched shunt settings, including continuous controls | `no_shunt_adjustments`         |
| `ChkTaps`          | Hold transformer tap ratios                                 | `no_transformer_ratio_control` |
| `ChkPhaseShifters` | Hold phase-shifter angles                                   | `no_phase_shifter_control`     |

`DynAssignSlack=YES` enables GridDyn's own slack selection when an island
lacks a reference. GridDyn retains explicit references and selects a PV bus
with upward MW reserve when it needs a new one. `ChkTaps` and
`ChkPhaseShifters` operate independently. The broader GridDyn
`no_tap_changer` flag continues to suppress both classes of discrete moves.
Use `--flags` to override imported settings after the case files load. For
example, `--flags=-no_transformer_ratio_control` allows ratio adjustments on
transformers whose equipment records enable automatic control.

## OPF cost data

When the parent is a `GridDynOptimization` and optimization is enabled in the
build, `loadAux` also reads generator costs into the optimization model. Cubic
PowerWorld input/output records with a zero `GenIOD` term become polynomial
cost curves in MW and dollars per hour. The mapping includes `GenIOA`, `GenIOB`,
`GenIOC`, `GenFuelCost`, `GenFixedCost`, `GenVariableOM`, and
`GenCostMultiplier`. Records with a nonzero cubic term or nonzero
`GenExtraFuelCost`, `GenExtraOMCost`, or `GenCostShift` are left without an
imported curve because GridDyn's DC OPF cannot represent those adjustments
faithfully. A regular `GridDynSimulation` still imports the physical network
without economic data.

In Python, request an optimization simulation to retain the curves:

```python
sim = gd.load("network.aux", type="optimization")
result = sim.optimization.opf(optimizer="highs")
```

PowerWorld generator `<SUBDATA BidCurve>` rows contain MW breaks and marginal
prices. The reader integrates those prices into total-cost breakpoints, using
the first price below the first break and the last price through the generator
maximum. These become GridDyn piecewise-linear cost curves. Convex curves can
be solved by the native DC OPF; nonconvex curves require the HiGHS backend.
HiGHS is recommended for large AUX OPF cases and mixed quadratic/piecewise
objectives; the native active-set solver can fail on a singular KKT system for
such a combination even when HiGHS solves the same model.
This import does not enable PowerWorld's commitment, reserve, area, or interface
OPF controls.

## Scope

The `loadAux` network reader currently imports:

- Case MVA base, areas, bus identifiers/names/voltage bases, starting voltages
  and angles, slack status, voltage limits, zones, and fixed bus shunts.
- Generator status, P/Q dispatch, limits, machine base, voltage setpoint, and
  local or remote voltage regulation. Local regulation uses the supplied bus
  voltage as its initial target, matching the RAW import; remote regulation
  uses the generator's target. The reader honors an explicit `0/0` reactive
  capability in the concise generator table or when a prefixed snapshot
  supplies both actual and scheduled Q at zero. Other prefixed exports retain
  the unspecified-limit convention. The power-flow-only generator option
  is honored.
- ZIP loads and fixed or stepped/continuous shunts. If an active voltage
  control row supplies no usable shunt blocks, the reader holds its nominal
  admittance fixed and reports the number of affected shunts.
- AC lines and two-winding transformers, including status, series impedance,
  charging, ratings, tap, phase angle, magnetizing admittance, and practical
  automatic controls.
- Three-winding transformers through the explicit PowerWorld star bus. When
  `TransformerWinding` branch rows are present, `3WXFormer` augments those
  three legs rather than creating duplicates. Winding taps are normalized from
  nominal kV to each terminal bus's base kV.

The reader skips unrelated PowerWorld data and script sections. It does not
import dynamics, DC transmission lines, FACTS devices, generator step-up
impedances, or the full range of PowerWorld control and contingency semantics.
Those should be added as separate, focused extensions.

## Case comparisons

The supplied ACTIVSg500, ACTIVSg2000, and ACTIVSg10k AUX files import and solve.
ACTIVSg10k imports 10,000 buses and 12,706 links, matching its RAW topology.
Both imports completed power flow in the October 2026 comparison. Across 9,700
buses with common IDs, the solved voltage magnitudes differ by at most
`0.00073` pu and by `0.000020` pu on average. The 300 explicit AUX star buses
use different IDs from the RAW reader's synthetic star buses and are excluded
from those voltage statistics.

The 10k convergence failure exposed several import differences. The decisive
one was the active phase shifter at 28737–28745: its AUX `XFRegMin/Max` values
were passed as per-unit power instead of MW, and its default from-side meter
had the wrong control direction. Its model limits were 2500–2800 pu instead of
25–28 pu on a 100 MVA base. Normalizing that control made the full AUX case
converge. The investigation also aligned local zero/zero generator reactive
limits, local voltage targets, and one three-winding physical tap (`0.4` on a
345/138 kV winding) with the RAW reader.

The solved models still differ in a few controls. For example, the AUX export
marks two LTCs near buses 40704 and 40783 as automatic while their RAW records
are manual. The AUX reader also infers PQ at bus 50458 where RAW explicitly
marks PV. These differences do not prevent the 10k power flow from converging,
but the AUX and RAW solutions should not be treated as identical.

### Current large-case AUX power-flow results (2026-12-12)

The ACTIVSg25k AUX file now completes power flow with default controls:
25,000 buses and 32,230 links. It is within the default 1% swing allowance.
Midwest24k AUX also converges with default shunt coordination: 23,643 buses
and 33,740 links. Its LCC DC line is reported as blocked because the imported
converter limits specify minimum alpha `0°` and minimum gamma `90°`; the AC
power flow therefore does not include an active DC transfer. The matching
Midwest24k RAW case has the same LCC limitation but also converges.

### Texas2k and Memphis standalone AUX cases

The Texas2k original, Texas2k summer peak, and Memphis exports use concise
`Gen` tables with `MWSetPoint`, `MWMax`, and `MWMin`. These fields now select
the static generator reader. The reader enforces explicit equal `MvarMin` and
`MvarMax` in this form, including zero/zero for fixed Q machines. For example,
Texas2k summer bus 1033 had a 5.564 MVAr mismatch when GridDyn treated its
generator as a voltage controller. Fixed Q leaves the shunt and network to
balance the bus.

The initial KINSOL `-11` pivots were shunt susceptance states at buses 2096
(Texas2k original), 3051 (Texas2k summer), and 84 (Memphis). The AUX reader
combines continuous local banks at a bus into one power flow state with each
bank's limits and target retained in the combined control curve. At Memphis
bus 84, the shunt keeps its susceptance while an active remote generator
equation controls the same voltage. `no_shunt_adjustments` also holds
continuous bank susceptance during the Newton solve.

All three cases converge with default controls and with
`--param=swingpallowance=0`. The largest bus Q residuals are 0.00002 MVAr
(Texas2k original), 0.00055 MVAr (summer peak), and 0.00001 MVAr (Memphis).
The Memphis case has an explicit slack at bus 954 and 188 generators. Its RAW
export contains circuit 2 between buses 54 and 55 in both the branch and
transformer sections. In a diagnostic copy of RAW with the extra branch
removed, AUX and RAW agree within 0.000003 pu and 0.0002 degrees.

### Texas2k 2025 transmission expansion inputs

The [Texas A&M Series25 release](https://electricgrids.engr.tamu.edu/texas2k-series25/)
provides an original 2016 case, a 2025 planning input before transmission
expansion, and a separate published 2025 Summer Peak case after expansion.
The [design paper, section 3](https://doi.org/10.3390/en18143844) describes
the new load and generation sites and the selection of transmission projects
from the candidate list.

The branch table in `Texas2k_2016_with_2025_subs_gen_load.aux` forms 305
islands from its 2,789 buses and 3,691 in-service branches. Its largest island
has 2,140 buses, and 16 islands with no generation contain 4,064.647 MW of
scheduled load. Slack assignment cannot supply those islands. The AUX lists
all 1,099 generators at their MW maxima. Each companion `GenDispatch` CSV
matches all 1,099 generators and schedules 85,759 MW in total, equal to the
case's nominal demand. These CSVs supply dispatch inputs and add no branches.
`Candidates.csv` lists 40,659 proposed lines. Their combined graph connects
all buses, but the file does not designate which lines to build.

A field audit confirmed that the planning export supplies nonzero
`LineC=0.00163` pu on transformer circuit 1 between buses 7161 and 7292.
The reader now preserves this charging and applies the same system-base
branch shunt fields to lines and transformers. The compact generator table
supplies matching zero Q output, setpoint, and limits for 313 generators.
GridDyn imports those generators as fixed Q. The file labels 152 in-service
shunts as continuous and supplies nominal admittance, but omits block data
and control targets. The reader warns and keeps their nominal values.
A rerun imported all 3,691 branches and diagnosed the same 305 islands.

Use `Texas2k_series25_case1_summerpeak` for AC power flow. Its released AUX
and RAW each solve in GridDyn with `--powerflow-only --param=swingpallowance=0`
and give one island with 2,751 buses, 5,344 branches, and 1,099 generators.
The expanded network also revises the bus list. It shares 2,750 bus IDs
with the planning input, which has 39 other IDs, and introduces one ID.
Reproducing the published operating point therefore requires the complete
Summer Peak model and its controls.

## Reader tests

`FileReaderTests` contains portable AUX fixtures for buses, areas, generators,
ZIP loads, shunts, branches, remote voltage regulation, three-winding star
legs, phase-shifter MW controls, solution options, and case metadata. The small network fixture completes a
power flow. A routing test covers an explicit uppercase `.AUX` format through
the `std::unique_ptr` overload of `loadFile`. Run them with
`--gtest_filter=SolverReaderTests.Aux*`.

The full ACTIVSg10k power-flow and metadata tests run when
`GRIDDYN_ACTIVSG10K_AUX` is set to the path of `ACTIVSg10k.aux`; they are
skipped when that external case is not available. They check the 10,000-bus
and 12,706-link import, convergence, and hierarchy references.
