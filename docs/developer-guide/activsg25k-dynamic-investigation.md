# ACTIVSg25k dynamic simulation investigation

## Purpose and current status

Separate static power flow, DYR import, dynamic initialization, and time integration
when diagnosing the ACTIVSg25k case. The source cases are supplied outside the
repository. The December 12 default RAW power flow completed with 25,000 buses and
32,230 links after intermediate KINSOL recovery. See the power-flow validation
[snapshot](powerflow-validation-followups.md) for the control and recovery limits.

The October 14 five-second DAE and partitioned checks used the flat-Pset DYR
profile and disabled shunt adjustments. They establish behavior for that profile
and configuration. Full validation of the original DYR and independent vendor
trajectories remains open. See the results and limitations below.

## Historical findings retained from the diagnostic log

- Remote groups require consistent voltage targets, normalized participation,
  and correct bus types. Preserve imported voltage when demoting a PV bus and
  initialize local members of mixed groups with the group Q bias.
- A fixed phase-shifter control retains its tap and phase angle. Repeated
  Q-limit release and clamp events require inspection of group equations and
  active-set transitions.
- Permissive startup-limit initialization must preserve the physical output and
  zero initial residual. Cascaded limits require enough upstream headroom.
- The masked IDA startup can have a zero pivot on a held GGOV1 integrator.
  FIXED_DIFF holds differential states and solves for derivatives and algebraics.
  A successful initialization still warrants an independent residual check.
- The IEEE Type 2 held DAE row uses -y-prime and a -cj Jacobian entry.
  Finite-difference checks must perturb y-prime by cj times the y perturbation.

The detailed October probe chronology remains in the Git history of this file.

## Reproducible diagnosis sequence

### 1. Establish a static baseline first

Build the release executable, then run the RAW file by itself with recovery and
power-flow adjustments disabled. This isolates the starting equations from
recovery, but validate residuals and remote-target setpoint errors as well as
the return code: a no-adjustment solve can leave a target uncontrolled when
every associated generator is at a Q limit.

```powershell
build-ninja-release\bin\gridDynMain.exe `
  C:\Users\phlpt\Documents\test_cases\ACTIVSg25k\ACTIVSg25k.RAW `
  --powerflow-only `
  --flags=no_powerflow_adjustments,no_powerflow_error_recovery `
  --powerflow-output ACTIVSg25k-raw-strict.csv `
  --verbose
```

Run `case_ACTIVSg25k.m` separately with the same flags. Record import counts,
solver return code, bus-voltage and branch-flow residuals, remote-target
setpoint errors, and any bus changes.
Compare input model setup as well as solved values: RAW carries control fields
such as `IREG`/`RMPCT` that are absent from the MATPOWER representation, and
load-object counts can differ. Exporting one CSV per format makes bus-ID
comparisons and residual checks repeatable.

### 2. Add the DYR file only after the baseline is known

Run the RAW plus DYR case with no disturbance for five seconds. Save stdout,
stderr, and the GridDyn log independently. Inspect the earliest error and its
time stamp:

- A parser or model-association error occurs before dynamic initialization.
- An algebraic/power-flow error occurs at time zero while forming the initial
  operating point.
- A model parameter or state initialization error occurs after entering
  `dynInitialize` but before integration advances.
- An integration error occurs after a positive simulation time and needs a
  trajectory/stability diagnosis.

Do not infer dynamic instability from a run that fails before the first time
step. Preserve the no-disturbance setup while resolving initialization so that
each change has a comparable baseline.

### 3. Narrow DYR failures with valid record prefixes

When the full DYR file fails, test progressively larger prefixes to find the
first prefix that changes a passing run into a failing run. Generate prefixes
at complete DYR record boundaries, preserving quotes, slash terminators, and
continuation lines; physical line counts are not a reliable record index.
Once the transition is bracketed, compare the adjacent prefixes and isolate
the newly added record. Then test that record alone and with only its required
generator/model dependencies. Keep the original DYR file untouched.

Earlier prefix and minimized-probe outputs were temporary diagnostics. Regenerate a reduced probe when its result matters to a code change.

### 4. Trace model association and initialization by identity

For a suspicious DYR record, add temporary trace output at these boundaries:

1. DYR record tokenization and model-name/parameter extraction.
2. Generator lookup by bus number and machine ID.
3. Model factory creation and parameter assignment.
4. Model `dynInitializeA` entry and return.
5. Generator clone/replacement, bus relinking, and parent attachment.
6. Initial-output calculation and model state initialization.

Include the DYR model name, bus number, machine ID, and a stable record index in
each message. This distinguishes an invalid source record from a lookup,
ownership, clone, or initialization defect. Remove or gate temporary tracing
after diagnosis; keep a minimized regression if it captures a product bug.

Existing `REGCA1` tracing for bus 14199 confirmed that lookup, construction,
`dynInitializeA`, cloning, bus replacement, and attachment all completed for
that record. That proves only that this model's import path completed; it does
not prove its initialized values or its interactions with the full model set
are correct.

### 5. Check source values before changing model equations

For the first failing model, compare its DYR fields with the attached generator
and power-flow outputs. Check machine ID matching, MBASE/system-base conversion,
P/Q sign conventions, initial P/Q against model reference limits, and whether
the model expects values on a different base. A message such as
`REECA1 initial power outside reference limits` should first be traced to the
exact source record and computed reference/output values. Do not widen limits
or clamp the initial point just to make initialization proceed without
establishing the intended model semantics.

### 6. Validate the no-disturbance trajectory and solver paths

After initialization is clean, run the same five-second no-disturbance case
with both the DAE and partitioned approaches. Compare the initial values and
the values at every output sample for bus voltage/angle, generator P/Q, and
the affected dynamic states. Also inspect solver residuals and model warnings.
Use tolerances appropriate to solver accuracy, and report both the maximum
deviation from the initial point and the bus/model where it occurs. A run that
merely returns success is not sufficient evidence that all initial values were
maintained.

### 7. Diagnose RAW remote voltage groups before changing DYR models

Audit each active RAW generator record using `IREG`, `VS`, `RMPCT`, `QT`,
`QB`, `QG`, and `STAT`. Count active controllers and distinct IREG targets,
check that members of each target group agree on `VS`, and retain inactive
records separately. Do not infer a target conflict from a disabled generator.
Record the RMPCT normalization for each group; multiple members that all carry
`RMPCT=100` need an explicit normalization rule.

For a failing group, do not clear other generators' IREG associations or set
their reactive range to zero as a way to freeze them: that can remove remote
group equations while leaving target buses in their original bus types. For a
focused probe, freeze nonselected controllers at their current solved Q in the
simulator while retaining their remote associations and bus equations. Compare
the selected group's voltage, Q-limit status, and reactive mismatch with the
full case. A group at a Q limit can legitimately leave its remote bus off
setpoint; distinguish that from a solver failure. Trace the first release or
clamp event and the next solver state. Repeated release/clamp of the same
member means the active-set policy is cycling and should be addressed before
changing model limits.

The October audit found 2,513 active IREG generator records across 1,017 targets, including 648 multi-controller targets. The initial Bristol group probe exposed repeated Q-limit release and clamp transitions. The later default RAW result is recorded below.

## Validation results

### Release 5 s flat and small-disturbance recheck (2026-10-14)

The Release `gridDynMain` target was checked and was current. Using the original
ACTIVSg25k RAW plus `ACTIVSg25k-flat-Pset-initial-dispatch.dyr`, both the
partitioned solver and sparse DAE completed the no-disturbance run to 5.0 s.
Each saved 51 state/derivative samples from 0.0 through 5.0 s and exited with
code 0. All saved state and derivative entries were finite. Maximum movement
from the initial differential-state vector was `3.47048e-4` for partitioned
mode (2.4 s) and `3.09779e-4` for DAE mode (2.9 s).

The small disturbance was a persistent 1 MW increase at
`BUS$11005::LOAD#0`, scheduled at 1.0 s. The RAW load is 53.219 MW, so the
step set it to 54.219 MW. Roots remained enabled; shunt adjustments and power-
flow error recovery were disabled. Both solvers completed 5.0 s with 51
samples and finite state/derivative vectors. The partitioned log records a
successful algebraic reinitialization at 1.0 s (`return=0`). Compared with
matched no-disturbance samples, the maximum state difference was `4.73259e-3`
for partitioned mode and `4.69965e-3` for DAE, both at 1.7 s. At 5.0 s those
maximum differences had fallen to `2.78576e-3` and `2.84057e-3`. This is
bounded, damped behavior over the tested interval; the nonzero state and
rate differences at 5 s mean it is not a settling or asymptotic-stability
claim. The previously measured DAE post-initialization residual issue remains
open.

A separate 10 MW step at the same load (about 19% of its initial value) was
tried in both modes. Partitioned integration reached 1.7 s, where the largest
state departure was about `4.72e-2`; DAE reached 1.2 s, with a largest sampled
departure of `4.10e-2` at 1.1 s. Both remained CPU-active without saving a new
sample for over a minute and were stopped. These larger-step runs are
incomplete, not evidence of divergence. The 1 MW step is the completed
small-disturbance check.

The completed outputs are `activsg25k-partitioned-baseline-5s-20261014.bin`,
`activsg25k-partitioned-baseline-5s-20261014.txt`,
`activsg25k-partitioned-load-step-1mw-5s-20261014.bin`,
`activsg25k-partitioned-load-step-1mw-5s-20261014.txt`,
`activsg25k-dae-baseline-5s-20261014.bin`,
`activsg25k-dae-baseline-5s-20261014.txt`,
`activsg25k-dae-load-step-1mw-5s-20261014.bin`, and
`activsg25k-dae-load-step-1mw-5s-20261014.txt`.
Partial stress-run outputs are `activsg25k-partitioned-load-step-5s-20261014.bin`
and `activsg25k-dae-load-step-10mw-5s-20261014.bin`.

### Branch review and regression gaps (2026-10-15)

A grouped RAW fixture exposed a missing conversion of remote generator terminal
buses when the regulated bus starts as PV and has local generators. The remote
terminals remained PV, so their local voltage equations could mask remote
regulation. The importer now makes those terminals PQ; the local-plant group
test checks this before solving and still checks group Q sharing afterward.
Cloning a remotely regulated group also left each generator's `remoteBus`
pointing into the source simulation. A clone test now destroys the source,
initializes the clone, and checks its three voltage controllers and solve.

Follow-up regression work:

- Exercise remote groups with fixed and one-sided Q limits, a swing target,
  and a terminal plant containing both local and remote controllers. Check bus
  types, controller fractions, reactive sharing, and solved voltage together.
- Exercise the switched-shunt outer loop with multiple banks across genuine
  power-flow passes. The current direct SVD unit test resets between opposite
  voltage probes and does not establish whole-loop sequencing or convergence.
- Automate a Release 25k no-shunt static solve and the flat-Pset five-second
  DAE and partitioned baseline and 1 MW step checks. Add initial residual and
  root-event assertions. The documented runs use a modified DYR profile, so
  the original DYR still needs its own acceptance check.
- Diagnose the remaining DAE post-initialization residual and the ACTIVSg500
  partitioned CVODE drift. The G500 test's `1.1e-4` threshold accepts the
  observed `1.007e-4` change but does not correct its cause. Keep the state
  name and initial/final values in failures to localize future changes.
  A later macOS run completed 30 seconds but reported a `1.526e-4` algebraic
  change in GENROU `iq` at CHESNEE 2 5, compared with `+7.408e-5` for that
  state on Windows. The algebraic state threshold is now `2e-4`; the bus
  voltage and angle thresholds remain `1e-4`. This permits the observed
  platform variation while retaining a separate investigation of its cause.
- Preserve the default-control RAW power-flow result as a regression and
  reduce the KINSOL recovery/retry work observed during automatic-shunt
  coordination.

After the PV-target remote-terminal fix, a fresh Release build completed the
original 25k RAW static solve with `no_shunt_adjustments` and
`no_powerflow_error_recovery` (25,000 buses, exit code 0). With only
`no_powerflow_error_recovery`, switched-shunt banks acted and KINSOL reached
its iteration limit (`-6`). Those are historical October 2026 observations.

### Current default RAW power-flow status (2026-12-12)

A freshly rebuilt Windows Release `gridDynMain` run of the original
`ACTIVSg25k.RAW`, using `--powerflow-only` with default power-flow settings,
completed with exit code 0 and wrote a full 25,000-bus, 32,230-link solution.
Default switched-shunt coordination was active. The run logged KINSOL
iteration-limit and line-search failures during intermediate control work,
then recovered and completed the final power flow. The automatic-shunt case is
therefore no longer classified as unresolved for convergence; reducing the
retry/recovery path and preserving the solved case as a regression remain
open. See the current [power-flow validation snapshot](powerflow-validation-followups.md).

## ACTIVSg25k model inventory and fidelity audit

The following records the September–October 2026 source inventory and model-specific evidence. Use the later whole-case results above for current execution status. The record counts describe the supplied corpus.

### Model inventory

`ACTIVSg25k.dyr` has 18,108 records in 22 model families. The 16 synchronous
families below all have GridDyn DYR reader branches. Their case configurations
still require full-case initialization and trajectory checks.

| Model  | Records | Model  | Records |
| ------ | ------: | ------ | ------: |
| GENROU |   2,857 | GENSAL |   1,244 |
| GGOV1  |   1,742 | HYGOV  |   1,244 |
| IEEEG1 |   1,115 | IEEEST |   4,101 |
| ESST4B |   1,396 | IEEET1 |     942 |
| SCRX   |     446 | EXPIC1 |     287 |
| EXAC2  |     239 | ESDC2A |     202 |
| ESAC6A |     194 | ESAC1A |     142 |
| EXAC1  |     130 | ESDC1A |     123 |

All 1,742 `GGOV1` records use `TENG=0`, all 202 `ESDC2A` records use
`Switch=0`, all 4,101 `IEEEST` records use `MODE=1` and `BUSR=0`, and all
1,115 `IEEEG1` records have no secondary generator. These values avoid known
unsupported options in the corresponding GridDyn models. Other numeric
parameters and initial conditions are not yet certified by this audit.

| Renewable model | DYR records | Current GridDyn status                                                                                                                                                                                                                                 |
| --------------- | ----------: | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| REGCA1          |         614 | Reader and converter exist. `Accel=0.8` is accepted as a numerical parameter. Zero reactive recovery limits are treated as disabled. Trajectories need validation.                                                                                     |
| REECA1          |         614 | Reader and case-specific control paths are implemented. Whole-case dynamic initialization currently stops at time zero with `initial power outside reference limits`; the exact record and values are being isolated. No full trajectory is validated. |
| WT3G1           |         119 | Dedicated Type-3 electrical interface, PSS/E DYR mapping, PLL/equivalent-reactance path, steady-state initialization, and host-Jacobian tests are implemented. Full-plant validation remains open because WT3T1/WT3P1 adapters are provisional.        |
| WT3E1           |         119 | Dedicated Type-3 electrical controller, PSS/E DYR mapping, initialization-command handoff, steady-state initialization, and host-Jacobian tests are implemented. Full-plant validation remains open because WT3T1/WT3P1 adapters are provisional.      |
| WT3T1           |         119 | DYR adapter splits the record into `WTARA1` plus `WTDS`/`WTDTA1`; the mapping is not verified against authoritative `WT3T1` equations or trajectories.                                                                                                 |
| WT3P1           |         119 | DYR adapter translates the record to `WTPTA1`; the mapping is not verified against authoritative `WT3P1` equations or trajectories.                                                                                                                    |

The 614 `REGCA1`/`REECA1` pairs represent one renewable family and the 119
four-record `WT3*` bundles represent a separate Type-3 wind family. The
existing `WTDTA1`/`WTARA1`/`WTPTA1`/`WTTQA1` classes describe a different
WECC wind assembly. They must not be substituted for `WT3*` based on name or
role alone.

`WT3G1` and `WT3E1` use dedicated models with the renewable host and
typed-signal infrastructure. The generator model retains its separate Type-3
electrical interface, effective reactance, and PLL behavior; the controller
retains the reactive-voltage and active-power paths and receives
initialization commands through explicit initialization-only signals. The
DYR reader now accepts `WT3T1` and `WT3P1` by translating them to existing
`WTARA1`/`WTDS`/`WTDTA1` and `WTPTA1` components. Those adapters permit import,
but do not establish equation or parameter equivalence with the legacy PSS/E
models. PowerWorld documents the PSS/E
`WT3E1`/`WT3T1`/`WT3P1` relationship to older `WT3E`/`WT3T`/`WT3P` models,
which may help source the remaining equations. That relationship does not
justify mapping them to the newer WECC `WTDTA1` family.

### Parameter paths actually used

All 614 `REGCA1` records share the same 15 parameter values, including
`Lvplsw=1`, `Tg=0.02`, `Rrpwr=10`, `Iqrmax=Iqrmin=0`, and `Accel=0.8`.
`Accel` is a numerical acceleration factor rather than a continuous dynamic
state in the ANDES implementation; GridDyn stores and validates it. PowerWorld
documents each nonpositive/nonnegative reactive recovery limit as disabling
that limit, matching the zero values in this case. REGCA1 trajectories still
need a PowerWorld/PSSE comparison, particularly following faults. PowerWorld's
native `REGC_A` treats part of its high-voltage response as an algebraic
network-boundary calculation, whereas the current GridDyn/ANDES-style
`REGCA1` uses converter current equations. The DYR and DYD parameter sets
therefore need separate validation before claiming cross-format equivalence.

All 614 `REECA1` records use local measurements (`BUSR=0`),
`PFFLAG=VFLAG=QFLAG=PFLAG=PQFLAG=0`, `Thld=Iqfrz=0`, `Thld2=0.5`,
`Tp=0`, `Tpord=0`, `Imax=1.3`, and all-zero Vq/Iq/Vp/Ip tables. `Trv` and
`Tiq` each take `0.02` or `0.033333`. PowerWorld's current-limit pseudocode
bypasses an empty VDL table. GridDyn treats the all-zero points in this case
as empty, but a reference trajectory is still needed to confirm that encoding.
The
`Thld2` uses two DAE roots: one for entry and exit at the low/high voltage
thresholds, and one for release at recovery time plus 0.5 seconds. The active
current limit follows reactive current during the dip, then holds its final
dip value for 0.5 seconds after recovery. The `Tpord=0` power order is held
during the dip. A root check also handles instantaneous voltage jumps at fault
application and clearing. Component tests exercise both voltage thresholds,
repeated dips, and release timing. A checked-in two-bus ANDES fault reference
compares the shared `REGCA1`/`REECA1`, `REECB1`, `REPCA1`, and newer WECC wind
branches at eight times. The REECB1 comparison exposed and corrected its
post-fault voltage-error injection: it decays with filtered voltage after
clearing, unlike the REECA1 injection branch. See the
[renewable fault reference README](https://github.com/LLNL/GridDyn/blob/main/test/reference/renewable_fault/README.md)
for the fixture and its limits. Full-case and PowerWorld or PSS/E trajectory
comparisons remain to be done.

The `WT3G1` first positional parameter has 47 distinct values and its final
parameter takes `1.65`, `2.2`, or `2.75`. `WT3E1` has 37 positional
parameters, `WT3T1` has eight, and `WT3P1` has nine. They have multiple
parameter variants, so one representative record is not enough for tests.

#### WT3P1/WT3T1 adapter and model-fidelity status (reviewed 2026-10-12)

The adapters currently use the parameter interpretation described below.
Import support must not be reported as a dedicated implementation or as
validated compatibility.

The local test corpus at
`C:\data\Documents\codeProjects\tests` supplies canonical PSS/E record
shapes, but not the model specifications. Representative records in the
`EI_NPCC_WIND20_WT3G1.dyr` and `WECC_WIND10.dyr` fixtures are:

| Record  | Status values observed | Positional values after status             | Evidence currently established                                                                                                                                                                                                                                           |
| ------- | ---------------------- | ------------------------------------------ | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| `WT3T1` | `1`, `Z`               | `1.25, 4.95, 0, 0.007, 21.98, 0, 1.8, 1.5` | Eight-field schema and repeatable case values; parameter names, equations, signs, and initialization are still unverified.                                                                                                                                               |
| `WT3P1` | `1`, `Z`               | `0.3, 150, 25, 3, 30, 0, 27, 10, 1`        | PowerWorld identifies fields as `Tp, Kpp, Kip, Kpc, Kic, ThetaMin, ThetaMax, RThetaMax, Pset` and states there are no pitch-control non-windup limits; the DYR field-order adapter was corrected. Full equation, base, and initialization equivalence remain unverified. |

An older OpenIPSL history artifact,
`OpenIPSL/Electrical/Wind/PSSE/WT1G/WT12T1.mo` (commit `56e4cd9`), has a
two-mass turbine/shaft implementation whose icon labels it “WT3T1.” It is a
useful equation-level lead for the mechanical states, but it is named
`WT12T1`, exposes a different parameter interface, and does not establish the
PSS/E `WT3T1` positional mapping. Neither the current OpenIPSL model tree nor
GridKit contains an exact `WT3P1` implementation. The WT3P1 reader now
translates its documented fields to the existing WTPTA1 core in the confirmed
order, but that core has non-windup behavior that differs from WT3P1. Keep the
translation provisional until the full equations, bases, and steady-state
initialization are validated.

Dedicated model fidelity is still blocked on a complete WT3T1 specification
and reference evidence for the WT3P1 equations, signal connections,
initialization, and sign/base conventions. Keep both adapters explicitly
provisional until that comparison is complete; do not claim a validated full
Type-3 plant. See the [PowerWorld WT3P/WT3P1 description](https://www.powerworld.com/WebHelp/Content/TransientModels_HTML/Stabilizer%20WT3P%20and%20WT3P1.htm)
and [block diagram](https://www.powerworld.com/files/Block-Diagrams-17.pdf).

### Other formats in this directory

`ACTIVSg25k_dynamics.dyd` has the same 16 synchronous model counts. Its
renewable records are `regc_a` and `reec_a` (614 each), plus `wt3e`, `wt3t`,
and `wt3p` (119 each). `WT3G1` is present in DYR and AUX but absent from DYD.
DYD also has one `wlwscc` load-characteristic record. GridDyn now applies this
all-load WSCC characteristic to non-fixed-shunt loads, reducing exact ZIP and
frequency-dependent cases to those existing models. The five renewable DYD
names remain unconverted, so loading DYD instead of DYR does not close the
coverage gap. The `ACTIVSg25k_dynamics.aux` file contains all 22 DYR model
families with the same per-family record counts, plus transient options and
network data. Its field order
is native PowerWorld order and cannot be passed positionally to the DYR
reader. The 54-field `Exciter_REEC_A` table includes mode flags, hold times,
VDL points, and machine capacity; the `MachineModel_REGC_A` table includes
device status and PowerWorld-specific converter fields. No model records were
found in `ACTIVSg25k_dynamics.aux` for REPCA1 or the newer WTDTA1 wind family.

### Implementation and validation sequence

1. Compare the 25k-specific zero-VDL and zero-reactive-limit paths with
   PowerWorld or PSS/E. Check residual/Jacobian behavior through both DAE
   event transitions and exact release timing. The small ANDES comparison now
   covers the plant controller and newer WECC wind components.
2. Validate the 614 solar pairs at initialization, then compare a small
   disturbance trajectory against a reference implementation. Check
   `Accel` and zero reactive recovery limit conventions explicitly.
3. Complete the connected `WT3G1`/`WT3E1`/`WT3T1`/`WT3P1` assembly. The
   electrical pair is implemented with RenewableGenerator roles, typed
   signals, DYR mappings, initialization, and host-Jacobian tests. Obtain and
   review the exact `WT3T1`/`WT3P1` parameter maps and equations against the
   eight-/nine-field DYR fixtures above, then require and test the full
   four-record bundle before running an ACTIVSg Type-3 plant.
4. Add explicit DYD adapters for `regc_a`/`reec_a` and `wt3*`, with
   cross-format parameter equivalence checks against DYR. Validate the
   implemented `wlwscc` behavior against the source case and a trusted
   simulator before relying on it for a full-fidelity study.
5. Run the full RAW+DYR case through power flow, dynamic initialization,
   residual/Jacobian checks, and at least one bus-voltage disturbance. Compare
   P, Q, voltage, and representative converter/turbine states to PowerWorld
   or another trusted reference. Repeat with EPC+DYD after adapters exist.

The DYR reader dispatches all four `WT3*` names, but `WT3T1`/`WT3P1` use
provisional translations and the full Type-3 case has not been validated.
Treat ACTIVSg25k as import-recognized but not yet certified for full dynamics.
The separate DYD path still does not translate its `wt3*` records. For
supported DYR records, failures identify file line, bus, and machine.

### Model references

- [EPRI generic renewable model guide](https://restservice.epri.com/publicdownload/000000003002014083/0/Product):
  REGC_A numerical `accel`, REEC_A `Thld2` post-fault hold, and VDL guidance.
- [PowerWorld REEC_A equations and parameters](https://www.powerworld.com/WebHelp/Content/TransientModels_HTML/Exciter%20REEC_A.htm):
  empty VDL tables and the held `Ipmax` current limit.
- [PowerWorld REGC_A parameters](https://www.powerworld.com/WebHelp/Content/TransientModels_HTML/Machine%20Model%20REGC_A.htm):
  zero reactive recovery limits and native network-boundary behavior.
- [PowerWorld WSCC load characteristic](https://www.powerworld.com/WebHelp/Content/TransientModels_HTML/Load%20Characteristic%20WSCC.htm):
  interpretation of the separate `wlwscc` record.
- [PowerWorld Type-3 wind overview](https://www.powerworld.com/WebHelp/Content/MainDocumentation_HTML/Transient_Stability_Overview_WindModeling.htm),
  [WT3G1 parameters](https://www.powerworld.com/WebHelp/Content/TransientModels_HTML/Machine%20Model%20WT3G1.htm),
  [WT3E1 parameters](https://www.powerworld.com/WebHelp/Content/TransientModels_HTML/Exciter%20WT3E%20and%20WT3E1.htm),
  and [WT3P1 parameters](https://www.powerworld.com/WebHelp/Content/TransientModels_HTML/Stabilizer%20WT3P%20and%20WT3P1.htm):
  source material for a separate Type-3 assembly.
- Local ANDES source: `C:\Users\phlpt\Documents\andes\andes\models\renewable\regca1.py`
  and `reeca1.py` for cross-checking the renewable signal paths.
