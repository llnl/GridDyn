# Changelog

All notable changes to this project after the 0.9.0 release will be documented here

The format is based on [Keep a Changelog](http://keepachangelog.com/en/1.0.0/).
This project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [unreleased]

### Added

- Added URST5T and EXDC1 exciters, the GENTPF synchronous machine, and
  dedicated MOTOR1, CIMTR2, and CIM5BL induction loads, with explicit DYR/DYD
  schemas, factory registration, model metadata, and regression tests.
  Motor import preserves equipment IDs and MVA bases and avoids counting
  negative-output generator carriers twice. Voltage/frequency trips use
  resettable timers and latched disconnection; CIM5BL includes circuit types
  A/B and pickup/breaker delays in cycles.
- Added native WSIEG1 and WEHGOV governors and a dedicated legacy ESAC8B
  exciter, with positional DYR/DYD readers. WSIEG1 accepts 36-field
  cross-compound and 34-field standalone lists; WEHGOV accepts 50-field full
  and 36-field compact curves; ESAC8B accepts its distinct 15-field list with
  KA before TA.
- Added WSIEG1 DB2 backlash with retained reversal history and servo feedback,
  and WEHGOV zero-flow initialization and settled shutdown/restart. The
  hydraulic closure extension does not model abrupt-closure water hammer.
- Added explicit DYD `def` reference profiles for these three models, with
  provenance warnings. PSLF-version defaults and independent vendor
  trajectories remain unverified.
- Added bus-scoped IEELBL DYR import through the existing IEEL load model,
  with bus templates taking precedence over IEELAL independently of record
  order.

### Changed

- Consolidated controller scalar values and analytic derivatives in
  `SignalMath.h`. Governor, exciter, and excitation-limiter helpers use the
  shared `value`, `state`, `input`, and optional `algebraic` fields.
- Cloning now copies declared parameters and flags from the model description,
  replacing hand-written member lists. `cloneModel` covers models with no other
  members to copy.
- Block-diagram exciters, governors, and excitation limiters share their
  residual, derivative, Jacobian, and limit handling in `BlockDynamics.h`.
- Exciters share one saturation setup, which reports the model name for invalid
  points. IEET1A and EXAC1A now reject negative saturation factors instead of
  silently disabling saturation.

### Fixed

- Fixed DYR parsing of multiline records, comments attached to the `/`
  terminator, and quoted machine IDs containing a slash. The new controller
  readers also accept numeric forms such as `20.`.
- Fixed WSIEG1 reference initialization when mechanical power and valve
  position differ, and WEHGOV PID branch wiring and zero-width deadband
  derivatives.
- Fixed WSIEG1/WEHGOV integration with the shared signal API after merging,
  including signed/unsigned loop comparisons rejected by Clang under `-Werror`.
- Fixed missing standard-library includes and namespace imports flagged by
  cpplint in the shared governor dynamics and WSIEG1/WEHGOV/ESAC8B models.
- Fixed clang-tidy findings in controller readers, equations, factory
  registration, and regression fixtures, with explicit index conversions,
  arithmetic grouping, const declarations, and named checkpoint fields.
- Fixed parameter values supplied with explicit units: MW `paux` in HYGOV4,
  GPWSCC, and the TGOV1 variants and MW gate limits in HYGOV now use the system
  power base; WSIEG1 `db1`/`err` and WEHGOV `speeddeadband` use the system
  frequency base; ESST3A/ESST4B `thetap` is in degrees; and block, relay, PMU,
  and motor time settings convert to seconds.
- Fixed settings lost or models changed by cloning, including basic links,
  three-phase, file, approximating, and SVD loads, deadband blocks, grabber
  sources, and three-winding transformers. Named function blocks and file
  sources can now be created and cloned, and matching objects across differently
  named trees no longer loops indefinitely. Cloned breakers keep their last
  reclose time instead of its negative. Cloning onto an existing object now
  replaces subobjects of a different type, such as a generator's governor,
  instead of partially updating them.
- IEEE Type 1, Type 2, DC1A, and DC2A exciters now reject non-finite saturation
  points and zero or negative time constants instead of dividing by zero.

## [0.13.0] - 2026-10-10

### Added

- Added native renewable and wind-generation models, including renewable plant
  controllers, grid-forming and distributed converters, and WT3/WT4 model
  families.
- Added and expanded generator, governor, exciter, stabilizer, voltage-limiter,
  and voltage-compensator models, plus bus/COI measurement sensors and
  protection relays.
- Added composite, CIM, electronic, and motor-load models, with improved load
  templates and DYR/DYD mappings.
- Added PSLF SQLite `.sav` input support and expanded PSS/E RAW and DYR, PSLF
  DYD, and EPC import coverage.
- Added in-memory Python recorder results through `as_dicts()` and
  `as_dataframe()`.
- Added installed CMake package config files that export the `Griddyn::gridDynMain`
  executable target and `Griddyn::griddynServer` when that executable is built.

### Changed

- Consolidated Python output into `sim.write_file(path, type=...)`; the output
  extension selects the writer unless `type` is provided.
- Organized Python solving and time-domain execution on their domain objects:
  use `sim.power_flow.run()` for power flow, `sim.optimization.opf()` for OPF,
  and `sim.time_domain.initialize()`, `sim.time_domain.run()`,
  `sim.time_domain.run_until()`, and `sim.time_domain.step()` for dynamic
  simulation. General actions remain available through `sim.execute(action)`.
- Standardized Python network collections on lowercase plural names such as
  `sim.buses` and `sim.generators`. Callers upgrading from 0.12 should replace
  `sim.powerflow()`/`sim.PFlow.run()` with `sim.power_flow.run()`, move
  `sim.initialize()`, `sim.run()`, `sim.run_until()`, and `sim.step()` to
  `sim.time_domain`, and use `sim.optimization.opf()` instead of
  `solve_opf()`. Replace `sim.TDS`, capitalized singular collection aliases,
  and format-specific output methods with `sim.time_domain`, lowercase plural
  collections, and `sim.write_file()`.
- Clarified that `.sav` denotes the PSLF SQLite reader; legacy binary PSS/E
  saved cases are not supported by that reader.

### Improved

- Expanded model-import diagnostics and validation for unsupported or malformed
  input, including checks that reject invalid PSLF `.sav` files before creating
  model objects.
- Expanded area AGC, reserve dispatch, scheduling, and controller signal-routing
  support.
- Added Ruff naming-convention checks to the Python library CI workflow.
- Expanded initialization, solver, and regression coverage for renewable,
  composite-load, protection, partitioned, DAE, and larger-network workflows.

### Removed

- Retired the FSKIT federation integration and its associated build and source
  files.

## [0.12.0] - 2026-09-25

### Added

- Added a compiled Python package with APIs for loading networks, power flow,
  dynamic simulation, parameter edits, and MATPOWER/PYPOWER export, plus runnable
  examples.
- Added continuous DC optimal power flow for supported polynomial costs, using
  the native solver or the optional HiGHS backend.
- Added `GENSAE` and expanded generator controls, exciters, and governors, along
  with broader PSS/E DYR mappings and EPC+DYD input support.
- Added native PSS/E `GENROE` and `IEEEX1` dynamic models with exact DYR-reader
  mappings, initialization/residual/Jacobian coverage, and component tests.
  `GENROE` uses its exponential saturation curve, while `IEEEX1` supports both
  the zero-`TB` direct path and the lead-lag path. Independent external
  trajectory comparisons remain follow-up validation work.

### Improved

- Expanded PSS/E RAW and MATPOWER compatibility, including transformer records,
  remote voltage control, tap data, and generator cost handling.
- Improved CVODE/SUNDIALS integration and expanded transient simulation
  validation for larger networks and dynamic model behavior.

## Earlier project notes (release version and date unspecified)

- Made major CMake and build-system changes.
- Added Braid solvers.
- Upgraded SUNDIALS to 3.1.
- Added HELICS integration.
