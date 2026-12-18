# WSIEG1, WEHGOV, and legacy ESAC8B

GridDyn provides separate native models and positional DYR/DYD readers for
these three families. Record lengths select explicit schemas; omitted fields
are rejected. Explicit DYD `def` records use documented reference profiles
and report their provenance in a warning. Native constructor defaults
are reference examples, not verified vendor defaults or a tuning prescription.
AC8B remains a separate model.

## Accepted parameter lists

Counts below exclude the bus, model name, and primary machine ID. The DYD
reader accepts the same payload after its normal bus/machine header and `:`.

| Model     |       Fields | Interpretation                                                                     |
| --------- | -----------: | ---------------------------------------------------------------------------------- |
| WSIEG1    |           36 | BUS2, ID2, followed by the 34 model parameters below.                              |
| WSIEG1    |           34 | Explicit standalone extension; no second machine.                                  |
| WEHGOV    |           50 | Twenty scalars, five gate-flow pairs, ten flow-power pairs.                        |
| WEHGOV    |           36 | Explicit compact extension with two gate-flow and six flow-power points.           |
| ESAC8B    |           15 | Legacy OPAL-RT/PSS/E list; KA precedes TA.                                         |
| All three | `def` in DYD | Explicit source-backed reference profile; PSLF-version defaults remain unverified. |

`def` must be the entire positional payload and is case-insensitive. DYR
continues to require a full parameter list. A truncated numeric list, unknown
keyword, or `def` followed by additional values is rejected.

Both DYR and DYD require an existing primary generator. A nonzero WSIEG1
BUS2 requires a distinct dynamic generator matched by bus and string machine
ID. BUS2=0 disables the second machine even when ID2 is a nonzero placeholder.
Standalone WSIEG1 records must have zero K2/K4/K6/K8. Unknown lengths,
nonfinite numbers, malformed tokens, and unsupported active options produce
explicit diagnostics. Numeric forms such as `20.` are accepted. DYR records
may span lines and contain comments attached directly to their unquoted `/`
terminator; a slash inside a quoted machine ID is preserved.

## Shared equations and merge compatibility

The governors use `GovernorBlockDynamics` for solver callbacks, limiter
roots, and accepted explicit substeps. WEHGOV advances its fast hydraulic
flow with a model-specific integration override. ESAC8B uses the exciter
block-dynamics helper. The scalar equations use
[shared controller signal math](signal-math.md), whose members are `value`,
`state`, `input`, and optional `algebraic` derivatives.

The signal-helper refactor changed the governor scalar member names. WSIEG1,
WEHGOV, and their shared dynamics now use the merged API throughout their
equations, Jacobians, roots, and stepping code. Solver-index loop dimensions
and bounded input counts also use compatible index types, resolving the
Clang `-Werror` build failures after merging. These fixes preserve the model
equations and parameter mappings described here.

## WSIEG1

The 34 model parameters are interleaved exactly as follows:

```text
K T1 T2 T3 UO UC PMAX PMIN
T4 K1 K2 T5 K3 K4 T6 K5 K6 T7 K7 K8
DB1 ERR DB2
GV1 PGV1 GV2 PGV2 GV3 PGV3 GV4 PGV4 GV5 PGV5 IBLOCK
```

K multiplies the intentional speed-deadband signal. T1 is the lead-lag
denominator and T2 its numerator. The valve servo uses T3, opening/closing
rate limits UO/UC, and position limits PMIN/PMAX. Its five-point curve feeds
four turbine stages. K1/K3/K5/K7 contribute to HP output 0; K2/K4/K6/K8
contribute to LP output 1. Fractions retain their supplied values and are not
normalized. Zero turbine times bypass the corresponding stage exactly.
Unused trailing `(GV,PGV)=(0,0)` slots are dropped after at least two active
curve points, as required by the AESO SEC_ST records. Other conflicting or
decreasing points remain errors.

For ERR=0, DB1 is a continuous deadband. For positive ERR and DB1, the
outside branch subtracts the signed ERR value instead of DB1. Nonzero DB2
is a backlash/play block initialized at the initial valve position. Its
output holds inside the band, follows `valve-DB2` while opening and
`valve+DB2` while closing, and holds again when motion reverses. A reversal
therefore traverses a total valve band of 2\*DB2 before the output follows
in the opposite direction. Both the valve-power curve and servo feedback
use this effective valve output, following the OpenIPSL wiring.

Retained output and direction update at accepted root checks and explicit
substeps. Residual and Jacobian evaluations do not mutate history. Limiter
stops, opening/closing transitions, initialization, cloning, and retained
state snapshots preserve the backlash state. DB2=0 is an exact bypass.
Negative DB2 is rejected. DB1=0 with nonzero
ERR is also rejected because the reference has a discontinuous nonzero
nominal-speed branch. The AESO records tested here use DB2=0 and ERR=0;
nonzero backlash has separate reversal and Jacobian tests.

Initialization inverts the valve curve to establish the requested mechanical
power. A retained offset relates GridDyn's mechanical-power command to the
initial valve reference. This prevents initial drift when the two values
differ. IBLOCK=1/2/3 initializes a zero minimum/maximum/both limits from the
initial valve position. Other initial upper-limit adjustments use GridDyn's
standard initialization policy. Cross-compound initial HP and LP powers must
be proportional to their respective summed fractions; inconsistent targets
are rejected. The secondary generator receives the same governor's LP output.

Native defaults follow the OpenIPSL example, with one explicit simplification:

| Parameters              | Native defaults                         |
| ----------------------- | --------------------------------------- |
| K, T1, T2, T3           | 30.32, 0.5, 1e-8, 0.1                   |
| UO, UC, PMAX, PMIN      | 0.4, -0.4, 1.5, 0                       |
| T4, T5, T6, T7          | 0.25, 10, 0.588, **0**                  |
| K1..K8                  | 0.307, 0, 0, 0.23, 0.2315, 0.2315, 0, 0 |
| DB1, ERR, DB2, IBLOCK   | 0.0006, 0, 0, 0                         |
| GV1..GV5 and PGV1..PGV5 | 0, 0.25, 0.5, 0.75, 2                   |

OpenIPSL's example T7=1e-8 is replaced by an exact bypass in the constructor
to avoid excessive explicit substeps. Reader records always override this
default, including an explicitly supplied positive T7. Native defaults have
nonzero LP fractions; a standalone imported record must specify its own
zero-LP data.

For DYD `def`, the profile keeps the source example's HP fractions unchanged
and zeros the unconnected LP fractions; it does not normalize or combine
the shafts. The remaining values are the native defaults in the table.
This supplies a standalone HP reference case, not verified PSLF defaults.

## WEHGOV

Both lists begin with:

```text
FEEDBACK RPERMGATE RPERMPE TPE KP KI KD TD TP TDV TG
GTMXOP GTMXCL GMAX GMIN DTURB TW SPEEDDEADBAND DPV DICN
```

The full list then contains:

```text
GATE1..GATE5 FLOWG1..FLOWG5 FLOWP1..FLOWP10 PMECH1..PMECH10
```

The compact list contains:

```text
GATE1 GATE2 FLOWG1 FLOWG2 FLOWP1..FLOWP6 PMECH1..PMECH6
```

Compact curves expand by repeating the supplied final point. This preserves
their interpolation and extrapolation rather than adding reference-default
points. Identical repeated points in full records are also collapsed.
Curve inputs must increase, outputs must be nondecreasing, and each curve
must contain at least two distinct points and some output increase.
Conflicting duplicate points and decreasing curves are rejected.

The governor contains the electrical-power transducer, speed deadband,
parallel PID, bounded pilot valve, bounded distribution valve, and gate
integrator. KI and KD operate on the **deadband output**, alongside the KP
branch. FEEDBACK=0 uses electrical-power plus gate-position droop.
FEEDBACK=1 omits electrical feedback and uses instantaneous PID-output droop,
as wired in the OpenIPSL governor. Its proportional/derivative algebraic loop
is solved analytically, including both sides of the speed deadband. The
published PowerWorld parameter label calls selector 1 gate-position feedback;
independent vendor trajectory comparison remains necessary to confirm variants.

The turbine uses all supplied gate-flow and flow-power points, hydraulic
head `(flow / gateFlow)^2`, water inertia TW, and DTURB damping. The full
50-field implementation intentionally uses the full curves in both
initialization and dynamics. OpenIPSL's top-level WEHGOV turbine exposes only
two gate-flow and six flow-power points, while its governor base class has
five/ten-point declarations; it is not a complete full-list reference run.

Initialization inverts the power and gate curves, seeds the hydraulic flow
and PID integral, and retains a reference offset for equilibrium. The
reference hydraulic division is singular at a fully closed gate. GridDyn
uses a documented **settled-closure extension**: close when gate flow falls
to 1e-6 pu, set water flow and mechanical power to zero, and freeze the
hydraulic state while closed. Reopen at 2e-6 pu gate flow to avoid repeatedly
rediscovering the same root. Zero-flow initialization requires zero initial
mechanical power. A nonzero no-load flow at zero power remains a normal open
hydraulic equilibrium when the supplied curve specifies it.

Positive-flow equations remain unchanged outside the closure interval.
Open-branch Newton trials use a 1e-6 denominator floor while the closure
event is pending. Explicit integration advances the water flow with the
analytic held-gate Riccati solution and the substep's midpoint gate, which
stays stable as the hydraulic time scale approaches zero. Root handling
preserves the closed/open mode and permits restart from zero water flow.
This extension models settled shutdown and restart; abrupt-closure water
hammer and independent vendor shutdown parity remain outside the validation.

TPE and TP may be zero bypasses; TD=0 requires KD=0. TDV, TG, and TW must
remain positive.

| Parameters                          | Native defaults                                     |
| ----------------------------------- | --------------------------------------------------- |
| FEEDBACK, RPERMGATE, RPERMPE, TPE   | 1, 1, 1, 0.5                                        |
| KP, KI, KD, TD, TP, TDV, TG         | 3, 0.36, 1.5, 0.1, 0.2, 0.2, 0.2                    |
| GTMXOP, GTMXCL, GMAX, GMIN          | 0.1, -0.2, 1, 0                                     |
| DTURB, TW, SPEEDDEADBAND, DPV, DICN | 0, 0.2, 0, 0, 0.05                                  |
| GATE and FLOWG                      | 0, 0.25, 0.5, 0.75, 1                               |
| FLOWP                               | 0, 0.2, 0.23, 0.4, 0.6, 0.8, 0.87, 0.9, 0.95, 1     |
| PMECH                               | 0, 0, 0.05, 0.35, 0.66, 0.82, 0.85, 0.86, 0.88, 0.9 |

These full-curve defaults come from the OpenIPSL governor base class and
are also used for the explicit DYD `def` reference profile.

## ESAC8B

```text
TR KP KI KD TD KA TA VRMAX VRMIN TE KE E1 SE1 E2 SE2
```

The dedicated legacy model has a voltage transducer, parallel PID with an
**unbounded integral**, derivative filter, bounded regulator lag, and
nonnegative field integrator. It does not introduce AC8B's PID-output limits
or rotating-exciter rectifier. A 21-field list under the ESAC8B name is
rejected; it is not default-filled or interpreted as AC8B.

| Parameters           | Native defaults from OPAL-RT |
| -------------------- | ---------------------------- |
| TR, KP, KI, KD, TD   | 0.02, 100, 0.8, 0.8, 1       |
| KA, TA, VRMAX, VRMIN | 100, 0.5, 9, -5              |
| TE, KE               | 0.08, 0.5                    |
| E1, SE1, E2, SE2     | 4, 0.4, 5, 0.5               |

Explicit DYD `def` uses this OPAL-RT profile. The reader warns that it is
a reference example and that PSLF-version defaults and trajectories are
unverified.

Reference initialization conventions are preserved:

- VRMAX=0 calculates `E2 * (max(KE, 0) + SE2)` and sets VRMIN to its negative.
- KE=0 calculates `VRMAXeffective / (10 * initialEFD) - SE(initialEFD)` and
  requires positive initial EFD.
- The PID integral starts at the initial regulator feedback divided by KA,
  including when KI=0.
- TA=0 is a direct bounded amplifier. TR=0 is a direct voltage measurement.
  TD=0 requires KD=0. TE must be positive.
- Quadratic saturation is disabled if either saturation factor is zero.
  With two positive factors, the saturation voltages must satisfy `0<E1<E2`.

UEL and OEL use GridDyn's additive/reducing action convention. The stabilizing
feedback export is zero, consistent with the reference. Independent limiter
coupling and vendor trajectories are still pending. The published constructor
defaults are not tuned to the older generic exciter stability fixtures; this
family has dedicated equation, limiter, and coupled-machine tests.

## References and validation

The equation audit uses OpenIPSL commit
`9a595ebfe42696650108dbaa47b112cf7afb24e1`:

- [WSIEG1.mo](https://github.com/OpenIPSL/OpenIPSL/blob/9a595ebfe42696650108dbaa47b112cf7afb24e1/OpenIPSL/Electrical/Controls/PSSE/TG/WSIEG1.mo)
- [Deadband2.mo](https://github.com/OpenIPSL/OpenIPSL/blob/9a595ebfe42696650108dbaa47b112cf7afb24e1/OpenIPSL/NonElectrical/Nonlinear/Deadband2.mo)
- [WEHGOV governor](https://github.com/OpenIPSL/OpenIPSL/blob/9a595ebfe42696650108dbaa47b112cf7afb24e1/OpenIPSL/Electrical/Controls/PSSE/TG/BaseClasses/WEHGOV/Governor.mo)
- [WEHGOV turbine](https://github.com/OpenIPSL/OpenIPSL/blob/9a595ebfe42696650108dbaa47b112cf7afb24e1/OpenIPSL/Electrical/Controls/PSSE/TG/BaseClasses/WEHGOV/Turbine.mo)
- [PowerWorld WSIEG1 parameter list](https://www.powerworld.com/WebHelp/Content/TransientModels_HTML/Governor%20WSIEG1.htm)
- [PowerWorld WEHGOV parameter list](https://www.powerworld.com/WebHelp/Content/TransientModels_HTML/Governor%20WEHGOV.htm)
- [OPAL-RT ESAC8B.mo](https://github.com/Opal-RT-Technologies-public/ephasorsim-modelica-library/blob/master/modelica/OpalRT/Electrical/Control/Excitation/ESAC8B.mo)

The downloaded ESAC8B source SHA-256 is
`9afa1c30169db61a3d5993f6f0e854fdb239664db51efdc2ec1bd449c96a9c01`;
its `computeSaturationQuadratic.mo` hash is
`604b27a9b52bd5587dedc15021bcf6e1a357fd1a7c3b83b8ae34a43557760ada`.

Native tests cover published equation vectors, equilibrium, zero-time
branches, analytic Jacobians, both WEHGOV feedback branches, valve/gate and
regulator limits, and cross-compound target handling. Reader tests cover
both formats and all accepted lengths, string secondary IDs, attached
comments, invalid layouts, native factories, and GENROU coupling.

An optional external test selects an AESO export with
`GRIDDYN_AESODYNAMIC_DYR`. It imports and initializes every active WSIEG1,
WEHGOV, and ESAC8B record and checks equilibrium residuals. This validates
the record population; it does not run the complete AESO network or compare
an independent Modelica/PSS/E trajectory.

Current validation evidence:

- Debug `FileReaderTests` and `GeneratorComponentTests` builds passed after
  the shared-signal merge fix.
- All 181 governor/exciter component tests passed, including eleven focused
  model tests for these additions.
- The implementation follow-up's complete reader suite passed 157 tests,
  including all twelve controller-reader tests and the 109-record external
  IEELBL regression. Two optional ACTIVSg10k AUX tests were skipped. All twelve
  controller-reader tests were rerun successfully after the merge fix.
- Both AESO v32 and v33 exports passed all 24 WSIEG1, four WEHGOV, and 39
  ESAC8B imports/initializations per export: 134 records in total. The two
  versions represent the same 67-controller population, not 134 unique machines.
- Strict local Clang 22 syntax checks with warnings treated as errors passed
  for `Governor.cpp`, `GovernorWsieg1.cpp`, `GovernorWehgov.cpp`, and
  `ExciterESAC8B.cpp`, including factory instantiation of the shared callbacks.
  This is local compiler validation, not a rerun of the hosted Linux CI job.
- The refreshed name inventory reports 573 DYR records without dispatch,
  down from 816 before IEELBL and these three additions.

Native equation/Jacobian checks and small coupled reference steps are
complete. The follow-up adds nonzero DB2, settled WEHGOV shutdown/restart,
and explicit DYD reference-default profiles. Independent Modelica/PSS/E
trajectories, vendor-specific default values, abrupt hydraulic-closure
physics, and general vendor-list variants remain open. MOTOR1 remains deferred.

Focused checks cover:

- Backlash opening, both reversal directions, the 2\*DB2 travel band,
  servo feedback, retained-state restoration, and analytic Jacobians. Trial
  equation/Jacobian evaluation is checked for unchanged retained history.
- Zero-flow initialization, shutdown, restart, closed-mode Jacobians, and
  fast positive-flow dynamics against the analytic held-gate solution.
- DYD `def` imports for all three profiles, selected parameter values,
  initialization, malformed/extra-field rejection, and continued DYR
  rejection of `def`.
- Coupled GENROU runs through backlash transitions and closed/open hydraulic
  roots. The shutdown fixture permits a closing overdrive after the
  governor/generator power-limit synchronization, and its startup command
  overcomes the retained PID integral's shutdown limit.

Run the portable model and reader checks from a source build with:

```powershell
.\build\bin\Debug\GeneratorComponentTests.exe --gtest_filter="Governor*:Exciter*" --gtest_color=no
.\build\bin\Debug\FileReaderTests.exe --gtest_filter="ControllerVariantReaderTests.*" --gtest_color=no
```

Set `GRIDDYN_AESODYNAMIC_DYR` to an extracted AESO v32 or v33 DYR export to
include its 67-record check; run once for each version. Without that variable,
the external-population test is skipped and the portable reader fixtures still
run. The IEELBL external test has its separate
[environment setting and command](https://github.com/LLNL/GridDyn/blob/main/docs/developer-guide/ieelbl-dyr-compatibility.md#validation).
