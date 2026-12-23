# Test architecture

Tests are grouped by what they establish, rather than by the format of the
fixture they happen to load. `test/CMakeLists.txt` is the source of truth for file
ownership and enabled targets.

| Layer                 | Target                                                                                            | Responsibility                                                                                                             |
| --------------------- | ------------------------------------------------------------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------- |
| Library               | `LibraryTests`                                                                                    | Core objects, model/parameter descriptions, solver metadata/API, and value utilities.                                      |
| Reader                | `FileReaderTests`                                                                                 | Parsing, parameter mapping, factory type, attachment/binding, rejection, and initialization of imported objects.           |
| Component             | `GeneratorComponentTests`, `NetworkComponentTests`, `EventComponentTests`, `SystemComponentTests` | Model equations, branch behavior, sparse derivatives, units, and component APIs.                                           |
| Interaction           | `DynamicSystemTests`                                                                              | Coupled model response, network events, protection transitions, solver continuation, and numerical diagnostic regressions. |
| Reference             | `ModelComparisonTests`                                                                            | Quantitative comparisons against independent simulator results or published reference cases.                               |
| Other system behavior | `PowerflowSystemTests`, `WorkflowSystemTests`, `ExecutableSystemTests`                            | Power flow, assembly/actions/checkpoints/outputs, and executable/runner behavior.                                          |
| Optional/extended     | `OptionalComponentTests`, `ExtraTests`, optional optimization and HELICS targets                  | Feature-dependent integration and extended/nightly coverage.                                                               |

Loading a DYR/XML file does not make a sustained controller-response test a
reader test. Readers may check initialization and equations to establish that
the imported object was built correctly; subsequent limit transitions and
network trajectories belong in interaction or reference tests.

## Dynamic files and helpers

- `test/readerTests/testDynamicModelReaders.cpp`: machine, load, and controller
  import/mapping checks formerly mixed into the comparison file.
- `test/systemTests/testControllerInteractions.cpp`: controller chains, required
  controller outputs, limiter transitions, and small-network solver comparisons.
- `test/comparisonTests/testModelComparison.cpp`: independent machine, governor,
  shaft, and network reference trajectories.
- `test/systemTests/testDiagnostics.cpp`: valid-network checks and deliberate
  nonfinite result/input regressions for the shared diagnostics.
- `test/libraryTests/testSolverDescriptions.cpp`: solver metadata and API checks;
  solver continuation remains in `test/systemTests/testSolverModes.cpp`.
- `test/componentTests/testGovernorDescription.cpp`: parameter/description checks,
  matching the existing machine and exciter description files.

`test/gtestHelper.h` / `test/gtestHelperFunctions.cpp` own common simulation
stages and diagnostic assertions. A diagnostic succeeds only with a zero result;
negative results mean it could not run. Passing `checkRequired=false` suppresses
the automatic GoogleTest failure so the caller can assert the returned result.

`test/dynamicTestHelper.h` owns shared small-case paths and assembly. It contains
no scenario-specific assertions. The fixtures under
`test/test_files/comparison_tests` are shared across readers, interactions, and
references; their directory name does not determine the test layer. Reference
generation/provenance remains under `test/reference/` and the reference JSON/CSV
files.

## Running tests

Build the required targets normally, for example on Windows:

```powershell
cmake --build build --config Debug --target DynamicSystemTests GeneratorComponentTests --parallel 4
ctest --test-dir build -C Debug --output-on-failure --no-tests=error -L Quick
ctest --test-dir build -C Debug --output-on-failure --no-tests=error -L Continuous
```

`Quick` selects explicit model/diagnostic and small-interaction filters. With
aggregate CTest registration, the generator and dynamic targets each have a
`.Quick` entry plus a complementary regular entry. Their filters do not overlap;
both entries carry `Continuous`, so the complete run executes each case once.
Use `-R GeneratorComponentTests` or `-R DynamicSystemTests` to include both
entries. Running the executable directly still runs its entire enabled suite.

Domain labels include `Library`, `Reader`, `Component`, `Model`, `System`,
`Dynamic`, `Interaction`, and `Reference`. `ExtraTests` remains `Nightly`.
`GOOGLE_TEST_INDIVIDUAL` registers individual GoogleTests with the same selection
labels instead of aggregate entries.

Keep ordinary test runs serial until legacy fixture output files have been
isolated. Some older block/recorder tests still use shared filenames. New tests
should use memory observations where possible, or a unique temporary directory,
and should check file-open/read results before using data.

## Adding and maintaining coverage

1. Choose the layer and register the file in exactly one target. Name suites and
   cases for the behavior being checked, not an implementation batch or date.
2. For numerical models, check a nontrivial equilibrium, an independent equation
   or response expectation, and state/input derivatives on relevant branches.
3. Exercise supported bypasses and limit entry/release. Models with timer,
   latch, delay, or selector history also need behavioral replay coverage.
4. In interactions, identify the expected model by bus/device and role. Check
   its output; another controller's response must not satisfy the assertion.
   Check run status, reached time, event application, and finite values.
   Compare against the same unforced case to exclude initialization drift. At
   a fixed-voltage bus, use a generator-power step to check machine frequency
   and a voltage-reference step to check the exciter.
5. Make size and existence checks fatal before indexing. Use scoped traces for
   model, solver, device, and sample time in parameterized scenarios.
6. Add cases to `Quick` deliberately after measuring them. Retain longer
   stability and external-reference coverage in `Continuous`; do not gate
   correctness on machine-dependent wall-clock thresholds.

Keep unsupported/experimental paths explicit. A commented or disabled case is
not passing coverage, and optional external-case skips should explain the
missing configuration. Preserve the existing supported cases when splitting
files; model aliases are not additional independent model coverage.
