# Dynamic test coverage and organization review

Reviewed December 22, 2026. The findings and measurements below describe the
baseline before the implementation follow-up. They do not establish correctness
of an untested model behavior.

The follow-up strengthens numerical diagnostics and named controller assertions,
separates reader/interaction/reference tests, moves solver/governor description
tests to dedicated files, and registers complementary quick/regular selections.
See [the current test architecture guide](test-architecture.md) for ownership,
labels, commands, and conventions. Timer/replay and the other proposed model
coverage additions remain a separate work list.

## Assessment

The suite has substantial coverage of model equations, initialization,
Jacobians, zero-time bypasses, saturation, limits, and small-network dynamics.
Adding more broad initialization sweeps would have less value than checking
stateful behavior and strengthening some existing assertions.

The executable groups in `test/CMakeLists.txt` are useful. All 89 C++ sources
under `test/` appear in that file, including optional tests and the explicitly
excluded diagnostic tool. There is no apparent orphaned C++ test file. However,
source files and test labels have drifted as models were added. CMake inclusion
does not imply that a test is active in the default build.

## Existing coverage worth retaining

| Area                             | Evidence in the current tests                                                                                                                                                                                                                                                                            | Practical limit                                                                                                                          |
| -------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------- |
| Synchronous machines             | `testGenModels.cpp` checks published initialization and perturbed equations, saturation, invalid parameters, and DAE/partitioned consistency.                                                                                                                                                            | Coverage depth differs by machine and branch.                                                                                            |
| Governors                        | `testGovernors.cpp` includes analytic trajectories, deadbands, valve/rate limits, nonlinear water dynamics, cross-compound connections, and a partitioned equation sweep. `testControllerVariantReaders.cpp` already couples WSIEG1/WEHGOV to GENROU, including reversal and hydraulic shutdown/restart. | The newest governors are not all in the small-network sweeps in `testDyn1.cpp`; additional cases should exercise distinct host branches. |
| Exciters and PSS                 | `testExciters.cpp`, `testLegacyExciters.cpp`, `testStaticWeccExciters.cpp`, `testStabilizers.cpp`, and `testPSS2BESAC2A.cpp` test independent equations, bypasses, rectifiers, limits, and input/state Jacobians.                                                                                        | Local correctness does not establish every controller combination or limiter takeover.                                                   |
| Renewables                       | `testRenewableModels.cpp` checks role binding, named measurements, signal derivatives, DYR ordering, mechanical feedback, DAE/partitioned modes, faults, and checked-in ANDES trajectories.                                                                                                              | The references exercise selected shared branches; their README documents excluded modes and weakly excited pitch dynamics.               |
| Dynamic loads                    | `testLoads.cpp` and `testMotorDQ.cpp` cover motor energy balance, starting, sag/recovery, stall/protection behavior, composite allocation, and partitioned equations.                                                                                                                                    | Replayed disturbances and restored protection state deserve more coverage.                                                               |
| Protection and measurements      | `testRelays.cpp` has active local breaker/reclose and fuse tests; measurement and grabber tests cover conversions and derivatives.                                                                                                                                                                       | Local relay tests do not replace a network test that crosses the same topology change.                                                   |
| Snapshots and state descriptions | `CoreTests.RegisteredModelsRoundTripEveryDeclaredLocalStateField`, description tests, the MotorDQ checkpoint test, and the IDA continuation/checkpoint test already exercise restoration.                                                                                                                | Declared-field round trips cannot detect an omitted history variable or prove equivalent subsequent dynamics.                            |
| External references              | `testModelComparison.cpp` includes ANDES machine, governor, exciter, bus-voltage, and shaft trajectories; renewable CSV references require no external simulator at test time.                                                                                                                           | Matching a reference for one operating point or branch is narrower than full model equivalence.                                          |

## Findings to address first

### 1. Numerical diagnostics can miss nonfinite results

In `src/griddyn/simulation/Diagnostics.cpp`, residual, algebraic-update,
derivative, and Jacobian checks use comparisons such as
`std::abs(value) > tolerance`. Those comparisons are false for NaN. The local
`dynamicResidualMismatchCount` in `testDyn1.cpp` has the same pattern.

Some trajectory tests independently check state finiteness, but a finite state
can still produce a nonfinite residual or Jacobian. Require finite state,
derivative, residual, and analytic/numerical Jacobian values before comparing
errors. Add tiny diagnostic tests with a deliberately nonfinite model result.
Also make negative diagnostic return codes fail: the shared wrappers currently
add a failure only when the mismatch count is greater than zero. Calls with an
explicit `EXPECT_EQ(..., 0)` already reject negative returns; standalone helper
calls do not.

### 2. Some controller interaction tests have a weak response assertion

`runGeneratorSetpointStepCase` in `testModelComparison.cpp` computes one maximum
change over all governors, exciters, and stabilizers in the five-machine case.
A response in one controller can satisfy the assertion even if the controller
of interest is disconnected. It also discards the return code of `run(2.0)`.

For each scenario, identify the expected responding controller, assert its
signal or state change, and check the run return code. Prefer expected direction,
steady gain, or selected analytic samples to merely observing any change. A
deliberately disconnected source should make the corresponding assertion fail.
Make vector-size checks fatal before indexing paired state vectors; the helper
currently uses a nonfatal size expectation before its comparison loop.

`testDyn2.cpp` also has several `simpleRunTestXML` cases that verify completion
without verifying the requested load waveform or resulting response. Strengthen
these existing cases before adding equivalent smoke tests.

### 3. `Quick` currently means the same thing as `Continuous`

Every target in `continuous_test_targets` receives both labels. That includes
the large ACTIVSg500 tests and extensive model/controller sweeps. There is no
separate fast dynamic selection. The usual configuration registers one CTest
entry per executable; `GOOGLE_TEST_INDIVIDUAL` enables per-case discovery.

Create an explicit fast selection using named test groups and filtered CTest
entries, or smaller targets where compilation/linking justifies the split.
Keep `Continuous` as the merge coverage group. Assign `Quick` only to the
selected fast entries, and add domain labels such as `Dynamic`, `Model`,
`Interaction`, and `Reference`. Ensure the regular run does not execute both a
whole binary and an overlapping quick slice unintentionally.

Measure runtime in release and debug builds before fixing the selection. The
existing coverage workflow already collects individual GoogleTest timings.
Use timings to choose cases, rather than assertions against machine-dependent
wall-clock durations.

### 4. Root and topology coverage is less active than the files suggest

`testRoots.cpp` contributes no default tests: three cases are experimental and
one is commented out. Eight link/fuse/breaker network cases in `faultTests.cpp`
are experimental. `DISABLED_GecoFaultCase` records a corrector-convergence
failure after a relay disconnects a line. The partitioned AC7B/AC8B load-step
sweep is also disabled with a documented KLU failure.

Keep those issues visible in a small exclusion register with the scenario,
reason, supported solver path, and replacement coverage. Do not enable them
blindly. An active small network trip/reclose test would add useful coverage
even though local relay tests and ordinary fault clearing already exist.

## Additional fast tests, in priority order

These are incremental to the existing tests. Each should use one local model or
a two-to-four-bus fixture, a fixed input sequence, and in-memory observations.
Local prescribed-time checks can test long physical delays without a long
network simulation. Model-specific parameters must remain physically valid.

| Priority | Proposed test                                  | Concrete assertion and distinct benefit                                                                                                                                                                                                                                                                                                                                                                              |
| -------- | ---------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| P0       | Nonfinite diagnostic rejection                 | A NaN residual, derivative, update, or Jacobian must produce a failing diagnostic; an invalid initialization stage must not report success. Protects the numerical checks used throughout the suite.                                                                                                                                                                                                                 |
| P0       | Targeted controller response                   | Upgrade existing setpoint cases to check the intended governor/PSS/exciter output and run status. Detects missing coupling hidden by another controller's response.                                                                                                                                                                                                                                                  |
| P1       | Checkpoint during an active timer or latch     | Capture REECA1 during recovery hold, MotorD during restart/trip delay, OEL4C during pickup delay, and WSIEG1 after a backlash reversal. Advance, restore, and replay the same inputs. Compare outputs, next transition time, latch status, and states. Extends field round trips to actual behavior.                                                                                                                 |
| P1       | Split-run equivalence across those transitions | Compare one continuous run with chunks immediately before, at, and after a transition. Extend the existing `DynTestSimpleChunked` pattern to these newer stateful models. Verify exactly-once event application and the same final outputs.                                                                                                                                                                          |
| P1       | Repeated disturbance in a coupled network      | Apply two short voltage dips separated by partial recovery to a renewable/controller and a protected motor on a shared bus. Verify timer restart, independent active/reactive release, motor connected fraction, and bus recovery. Local second-dip tests already exist; the new value is simultaneous network feedback.                                                                                             |
| P1       | Controller/protection topology change          | In a small network, trip and reclose a line monitored by plant control or a measurement source. Check terminal connectivity, transfer, measurement validity, controller freeze/release, and post-event residuals. Extends local relay and REPCB reclosing checks to the full event/solver path.                                                                                                                      |
| P1       | Newest governor host branches                  | Add TGOV3 fast-valving and GAST2A delay/temperature-selector scenarios against one proven machine/exciter baseline. Extend WSIEG1 cross-compound coverage to two generators with different ratings. WSIEG1/WEHGOV already have GENROU step and root-transition tests in the reader target; do not duplicate those. Check mechanical power and branch-specific transitions, then assembled Jacobians where supported. |
| P2       | Power/base consistency under composition       | Compare one 100 MVA device with two otherwise equivalent 50 MVA devices, each carrying half the physical MW/MVAr, on the same bus. Compare total terminal power and short response. Preserve total kinetic/stored energy and convert dimensional parameters where required. Extends existing scalar base/sign tests to assembly.                                                                                     |
| P2       | Instance isolation and reordered assembly      | Use two differently configured instances and reorder their creation/attachment. Perturb one input and compare outputs and assembled sparse derivatives. Check that unconnected states do not affect the neighbor and connected measurements affect only their subscribers. Existing sensor independence and record-order tests are useful starting points.                                                           |
| P2       | Quantitative small-signal controller chain     | Use a known governor gain/time constant and a PSS/exciter chain away from limits. Check a few analytic response samples, terminal/mechanical power balance, and the PSS diagnostic switch. This gives stronger evidence than general boundedness while keeping the fixture small.                                                                                                                                    |
| P2       | Solver agreement through one meaningful event  | For a supported model chain, compare DAE and partitioned terminal P/Q, voltage, speed, and transition time after the same step or fault. Repeat at a smaller partitioned step if needed to distinguish a coupling defect from integration error. Many models already run under both modes; focus on comparing their behavior.                                                                                        |

Keep independent reference additions focused: WSIEG1/WEHGOV/GAST2A and legacy
ESAC8B trajectories, active renewable current-limit priorities, and a wind
disturbance that actually moves pitch would strengthen external validation.
Check in a few reference samples with simulator version, parameters, units,
event times, and tolerances; regeneration should remain separate from CTest.

## File organization

The present executable grouping can be retained initially. The highest-value
cleanup is to give each source file a clear responsibility.

| Current location                                                              | Suggested adjustment                                                                                                                                                                                                                                                                              |
| ----------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `comparisonTests/testModelComparison.cpp` (3,833 lines)                       | Split reader mapping/rejection tests into reader files; place ordinary controller/network interactions under system tests; retain independently referenced trajectories in comparison files grouped by machine/governor/shaft. Some existing `NewControlReaderTests` are actually dynamics tests. |
| `componentTests/testRenewableModels.cpp` (4,424 lines)                        | Split local converter/electrical/plant/wind models, reader binding, coupled dynamics, and reference comparisons. Put standalone PLL/ROCOF/FREQDIV/COI tests in a measurement file owned by `EventComponentTests`; retain sensor-to-generator coupling with the renewable interaction tests.       |
| `componentTests/testExciters.cpp` (4,413 lines)                               | Separate coherent AC/DC/static model families and their common numerical helper. Keep native model tests distinct from reader tests and network scenarios. Preserve the useful existing legacy/static-WECC separation.                                                                            |
| `componentTests/testGovernors.cpp` (3,055 lines)                              | Move `GovernorDescriptionTests` to a description file, matching the existing machine/exciter description files. Group steam/gas/hydro local equations by family; put network and shared-generator coupling in interaction files.                                                                  |
| `componentTests/testPSS2BESAC2A.cpp`                                          | Split the independent PSS2B and ESAC2A model tests. Keep their joint assembly tests in a clearly named interaction file.                                                                                                                                                                          |
| `systemTests/testDyn1.cpp`, `testDyn2.cpp`, `faultTests.cpp`, `testRoots.cpp` | Use descriptive names such as initialization, controller load steps, chunked events, faults, and protection transitions. Keep the existing sweep helpers, but parameterize cases where individual filtering and failure isolation would help.                                                     |
| `systemTests/testSolverModes.cpp`                                             | Move the three solver metadata/API tests to library tests; keep IDA step-limit continuation/checkpoint behavior in system tests.                                                                                                                                                                  |
| `readerTests/testExampleReaders.cpp`                                          | Retain format/assembly checks there; separate substantial dynamics scenarios if the file is split. An imported case finishing a run is not solely a reader test.                                                                                                                                  |

Avoid moving all fixtures at once. `test_files/comparison_tests` is shared by
reader and model tests; rename or subdivide it only after documenting users.
`test/reference/renewable_fault` is a good example of a fixture with clear
provenance and regeneration instructions. Add a short `test/README.md` mapping
targets, files, fixtures, labels, and commands. Treat `docs/gtest-migration-plan.md`
as historical: its opening description of the primary suite as Boost.Test and
its current-status section no longer match `test/CMakeLists.txt`.

Before enabling per-case parallel execution, isolate output files. For example,
several block tests write and remove the same `blocktest.dat` under the source
fixture directory. A fresh directory for each test prevents collisions and
stale-file false positives. The same requirement applies to temporary DYR
files named only with process-local object IDs.

## Sustainable coverage for each new model

Use a capability checklist, with explicit reasons for unsupported paths:

1. Construction, valid parameters, clone type, and reader mapping where supported.
2. Equilibrium at a nontrivial operating point, with finite values and small residuals.
3. An independent equation or trajectory expectation at a perturbed point.
4. State and input Jacobians, including one active nonlinear/limit branch.
5. Bypass/limit entry and release, with declared zero-time semantics.
6. One host interaction and applicable DAE/partitioned path.
7. Behavioral replay for any timer, latch, delay history, or selector memory.

Existing factory and state-description sweeps cover much of item 1; extend them
instead of duplicating them in every file. Track the remaining capabilities by
canonical model type rather than counting aliases or assuming factory
registration proves dynamics. Small representative interaction sets are more
maintainable than a full Cartesian product of every model.

## Runtime validation

All six affected targets rebuilt successfully with a normal single-worker
Debug build. The initial parallel MSBuild attempt failed during project-reference
resolution with zero reported errors; the repository's Path/PATH workaround was
not used because its specified error did not occur.

All six complete CTest entries passed, with **1,206 passing GoogleTests**, four
skipped external-case checks, and two disabled cases:

| Target                    | Passed GoogleTests | Skipped | Disabled | CTest wall time |
| ------------------------- | -----------------: | ------: | -------: | --------------: |
| `GeneratorComponentTests` |                549 |       0 |        0 |         20.32 s |
| `NetworkComponentTests`   |                100 |       0 |        0 |          2.21 s |
| `ModelComparisonTests`    |                117 |       0 |        0 |         29.58 s |
| `DynamicSystemTests`      |                 55 |       0 |        2 |        175.01 s |
| `EventComponentTests`     |                224 |       0 |        0 |         36.81 s |
| `FileReaderTests`         |                161 |       4 |        0 |         50.22 s |

Per-case XML results are under `build/dynamic-review-results/`. These results
cover the current enabled configuration, not experimental, disabled, or optional
solver paths absent from this build. The skipped reader cases require
`GRIDDYN_IEELBL_DYR`, `GRIDDYN_AESODYNAMIC_DYR`, or `GRIDDYN_ACTIVSG10K_AUX`.

The two disabled dynamic-system cases are the partitioned AC exciter sweep and
the GECO relay fault case discussed above. They are not counted as passing tests.

### A verified fast model selection

This existing selection passed all **204 tests in 0.85 s of GoogleTest time**
(about 1.54 s including process/tool overhead on this machine):

```powershell
& .\build\bin\Debug\GeneratorComponentTests.exe `
  '--gtest_filter=GovernorModelTests.*:ExciterModelTests.*:StabilizerModelTests.*:WeccLimiterTests.*:DistributedModels.*:ControlSignalRouting.*:Csvgn1Tests.*:Pss2bTests.*:Esac2aTests.*:StaticWeccExciterTests.*'
```

It is a useful starting selection, not complete dynamic coverage. Add targeted
machine, renewable, replay, and network cases to it as distinct slices.

In the full generator run, four `ExciterTests.BasicStabilityTest*` cases used
9.27 s of test time. The 58 `GovernorModelTests` used 0.124 s, and the 76
`ExciterModelTests` used 0.024 s. This supports keeping equation/branch tests in
the fast selection while retaining longer stability tests in `Continuous`.

The full dynamic target is dominated by ACTIVSg500 partitioned tests (the two
CVODE/KINSOL load steps used 29.94 s and 23.05 s), older factory-wide fault
sweeps, and the pulse/sine cases in `testDyn2.cpp`. Small interaction sweeps are
considerably cheaper: the 24-case target-machine DAE load-step sweep used
1.015 s, the 12-case newer-controller combination sweep used 0.655 s, and the
three-case GENROU DAE fault sweep used 0.512 s.

Three old recorder tests account for about 35 s of the event target. The
ACTIVSg500 RAW round-trip/power-flow case accounts for about 23 s of the reader
target. Those are further candidates for the broader `Continuous` selection.

These are one-run Debug measurements for selecting tests, not portable
performance limits. The separately executed fast filter repeats cases from the
full generator run and must not be added to the unique passing-test count.

## Implementation follow-up validation

The implementation follow-up passed all ten broader CTest entries across the
affected targets and the IEEE300 power-flow smoke test. The final reader/file
moves were checked with the complete reader target and the relocated interaction
cases; the strengthened controller scenarios were then rerun together.

Combining the latest results for each case gives **1,326 passing GoogleTests**,
four external-case skips, and two existing disabled cases. No original scenario
was removed. The ESST2A mapping/response case was split, missing-controller and
nonfinite diagnostic regressions were added, and two explicit voltage-reference
scenarios supplement the fixed-voltage machine power-step cases.

The final `Quick` selection contains **238 tests** in two complementary CTest
entries and passed in **1.49 s** on this machine. The ordinary entries exclude
these cases, so a full `Continuous` run does not repeat them. Aggregate and
individual GoogleTest registration were both verified with an isolated probe,
including distinct domain/Quick labels and nonoverlapping selection.

Controller response is now measured against an otherwise identical unforced
case with a minimum change of `1e-6`. The two fixed-voltage cases check machine
frequency under the power step and exciter output under a separate `0.005 pu`
voltage-reference step. This removes the former acceptance of changes at the
`1e-7`/`1e-10` scale as proof of exciter response to a power command.

Detailed XML results and build logs are under
`build/dynamic-strengthening-results/` and `build/dynamic-strengthening-*.log`.
The current architecture and commands are documented in the
[test architecture guide](test-architecture.md).
