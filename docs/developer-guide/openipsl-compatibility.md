# OpenIPSL dynamic-model assessment

This document inventories the local OpenIPSL Modelica library as potential GridDyn C++ models and validation references. It uses the same evidence standard as the [ANDES compatibility roadmap](andes-compatibility.md): a shared model name or state count is not evidence of compatible dynamics.

## Source snapshot and scope

The assessment was refreshed from `C:\data\Documents\codeProjects\OpenIPSL` at commit `8155c73f51ceeec935eb158247c7c043eb697ff5` (2026-04-13). Its package metadata identifies it as OpenIPSL `3.2.0-dev`. The inventory below covers the primary models under `OpenIPSL.Electrical`; it deliberately groups base classes, helper blocks, connector variants, and examples under their composed model rather than treating each as an independent GridDyn feature.

An incremental model-correction audit on 2026-10-30 covered the October 28
pull to `9a595ebf` (63 commits beyond that inventory snapshot). It identified
and corrected the PSAT `Order5_Type1` stator-reactance, initialization, power,
and Jacobian equations in `GenModel5`; the related Type-2 d-axis coefficient
and nonzero-`Taa` initialization; and CSVGN1's limited-regulator feedback and
zero-`T4`/zero-`T5` branches. See [CSVGN1 model notes](csvgn1-model.md).
GridDyn's MNLEX2 already holds its state at the limits, matching OpenIPSL's
new default. GENTPJ now also uses the direct saturated q-axis phasor formula
for initialization, replacing its iterative angle solve. The new REGFM_A1
models and the PowerFactory PVD1/GE wind changes remain separate reference
families, rather than changes to GridDyn's ANDES-based converter models.
Future OpenIPSL references must also include the corrected SMIB radian
angles and URST5T terminal-voltage input. This audit used source equations;
direct Modelica trajectory comparisons remain pending.

STAB2A was added and its reader integration audited on 2026-10-30. The native
model has DYR and compact DYD mappings, terminal-power input, exact zero-time
branches, and DAE/partitioned regression coverage. See
[STAB2A model notes](stab2a-model.md) for parameter order and supported scope.

GridDyn model/import status was reviewed against the working tree on
2026-10-04, with PSS2B/ESAC2A/ESST2A updated on 2026-10-22; no single commit
identifies the state because the tree contains
uncommitted model work. The current DYR reader recognizes the conventional
models listed as implemented below, the main WECC renewable chain, current
WECC wind submodels, measurement models, and provisional adapters for legacy
`WT3P1`/`WT3T1` records. “Implemented” means a native model or import path is
present; external trajectory validation, unsupported parameter modes, or
case-level assembly checks may still be open.

For the next planning cycle the active scope is positive-sequence,
transmission-side dynamic simulation. Distribution feeders, native
three-phase/unbalanced networks, DQ microgrid/circuit models, EMT, and
mono/tri coupling are recorded as future work but are deliberately excluded
from the near-term model queue.

OpenIPSL is Modelica source, not an input format that GridDyn can read. GridDyn currently has optional FMI 2 import support in `src/fmi/`, but no Modelica or OpenIPSL reader. There are therefore two distinct integration routes:

1. **Native C++ model:** port a Modelica model's equations and parameters into GridDyn, add the normal input/attachment path, and validate it against captured OpenIPSL results. This is the preferred path for common synchronous and renewable models.
2. **FMI boundary:** compile a pinned OpenIPSL model with a Modelica tool and use a GridDyn FMI wrapper. This is suitable for an isolated pilot, but is not native OpenIPSL support and still needs interface, initialization, event, and solver-coupling tests.

## GridKit supplemental assessment

The local GridKit checkout at
`C:\data\Documents\codeProjects\GridKit` commit `de7bea18` is an additional
C++/documentation reference. Unlike OpenIPSL, it also supplies JSON dynamic
cases, solver configurations, and some reference trajectories. GridKit model
directories must be classified carefully: a detailed `README.md` is an
equation source, whereas `.cpp`/`.hpp` sources identify an implementation that
can be run as a comparison target.

| Family | GridKit implementation present | GridKit equation reference only | Validation/examples present | Planning use |
| --------------- | ------------------------------ | ------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------ | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Machines | `GENROU`, `GENSAL`, classical | — | Self-contained GENSAL two-bus reference; ACTIVSg200/500/10k and WECC240 cases | Use the GENSAL two-bus trajectory and large-case initial states to complement OpenIPSL tests. |
| Governors | `GASTPTI`, `HYGOV`, `TGOV1` | `GGOV1`, `IEEEG1` | Self-contained TGOV1 reference; WECC240 contains GAST/HYGOV/TGOV1; ACTIVSg500 JSON contains GAST | GAST has both independent OpenIPSL/ANDES equations and a GridKit implementation/case path. GGOV1/IEEEG1 documentation is useful but not an executable reference. |
| Exciters | `IEEET1`, `ESDC1A`, `SEXS-PTI` | `ESAC6A`, `ESDC2A`, `ESST4B`, `EXAC1`, `EXAC2`, `EXDC1`, `EXPIC1`, `SCRX` | Self-contained IEEET1 two-bus reference; large cases exercise IEEET1/ESDC1A/SEXS | EXPIC1 now has a detailed equation and initialization reference, but no GridKit implementation or direct trajectory case. Treat its GridKit model as a specification, not an oracle. SCRX and the AC/DC models gain documented equations. |
| Stabilizers | `IEEEST` | `PSS1A` | Large cases | Retain IEEEST as a direct candidate; PSS1A is a new source-backed planning candidate. |
| Renewable chain | `REGCA`, `REECB`, `REPCA` | — | WECC240 JSON case and aggregate reference traces | GridKit supplies an independent implementation and case reference for the positive-sequence renewable chain. Use it for equation/trajectory comparison; the GridDyn chain is now implemented and validation-pending. |

GridKit's PowerElectronics source also includes `DistributedGenerator`,
`MicrogridBusDQ`, `MicrogridLine`, `MicrogridLoad`, `InductionMotor`, a circuit
synchronous machine, and basic circuit elements such as `LinearTransformer`,
`TransmissionLine`, `VoltageSource`, `Capacitor`, `Inductor`, and `Resistor`.
These are DQ, circuit, or distribution-oriented models and are explicitly
deferred from the near-term positive-sequence transmission roadmap.

The GridKit EMT directories currently contain README documentation but no
compiled `.cpp`/`.hpp` model implementations. EMT is therefore a deferred
architecture/documentation topic, not an available implementation source.

GridKit's runnable artifacts are not all available for every directory. In
particular, `ACTIVSg500.case.json` and its validation solver/reference traces
are present; `ACTIVSg200`, `ACTIVSg10k`, and `WECC240` have JSON cases; but the
local `ACTIVSg2000` directory contains only documentation and a one-line
image. A GridKit `README` that calls a model "unimplemented" is useful
negative evidence and must not be mistaken for a runnable case.

## Priority and status

Priority reflects expected usefulness, reuse of existing GridDyn code, and prerequisite cost. It is intentionally rough, not a commitment.

| Priority | Meaning |
| ------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------- |
| **P0 — validate now** | A close GridDyn implementation already exists; create OpenIPSL references and establish equation/trajectory parity before adding more models. |
| **P1 — high-value native work** | Common dynamic model or enabling interface; begin after, or alongside, the relevant P0 baseline. |
| **P2 — targeted extension** | Valuable for particular studies, but specialized or dependent on P1 infrastructure. |
| **P3 — architectural/research** | Requires unbalanced, electromagnetic, stochastic, or other GridDyn capabilities beyond a self-contained positive-sequence model. |

| Status | Meaning |
| -------------------- | ----------------------------------------------------------------------------------------- |
| Implemented | GridDyn has the native model and reader/unit coverage; direct OpenIPSL parity may remain. |
| Existing candidate | GridDyn has a plausible model, but no OpenIPSL parity result. |
| New model | GridDyn lacks a model-specific analogue. |
| Structural extension | The primary missing piece is a connection, controller, measurement, or event interface. |

No row is currently numerically validated against an executed OpenIPSL case. `GENCLS` has been audited against the OpenIPSL equations and tested against the equivalent ANDES/PSS/E formulation, but a captured Modelica trajectory is still required for direct cross-tool parity.

## Priority overview

| Order | Deliverable | Why it comes first |
| ----- | ------------------------------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| 1 | Complete the P0 synchronous-machine and basic-control reference suite | Capture direct OpenIPSL trajectories for implemented `GENCLS` and the remaining candidates to establish cross-tool parity. |
| 2 | Validate implemented `GENSAL`, `HYGOV`, `GGOV1`, `ESST4B`, `IEEET1`, and `SCRX` | The implemented models now cover the largest conventional additions; capture external trajectories for the remaining parity checks. |
| 3 | Validate the renewable foundation and Type-3 wind bundle | The main converter/control chain and WT3/WT4 electrical models have native DYR paths. `WT3P1`/`WT3T1` DYR adapters now translate to existing wind components; mapping fidelity and full-plant trajectories remain open. |
| 4 | P2 specialized excitation controls and validation | Validate native `EXPIC1` and `ESAC6A` against external trajectories; use GridKit references to scope the remaining specialized exciters. |
| 5 | P3 three-phase, mono/tri, and VSD models | Requires an unbalanced multi-conductor network and is not a direct extension of GridDyn's present positive-sequence dynamic path. |

The priorities below reflect implemented components and remaining validation.
The demand overlay separates case frequency from model equivalence.

## Synthetic-case demand overlay

The P1/P2 ordering above is adjusted using the dynamic-model inventories in
[the ACTIVSg plan](activsg-dyr-compatibility-plan.md) and the Texas7k demand
section of [the ANDES roadmap](andes-compatibility.md). Counts below are the
sum of the five ACTIVSg cases and Texas7k, where a Texas7k record exists. An
external source means an equation-level model is available for audit or port;
it does **not** mean that GridDyn support is complete or that similarly named
models are interchangeable.

| Demand group | Synthetic-case records | Exact external source(s) | Revised priority / action |
| ----------------------------------------------------- | ---------------------: | ------------------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `GGOV1` | 6,977 | OpenIPSL; PowerDynamics (experimental); ANDES inventory | **Implemented; external trajectory open.** Native equations, DYR mapping, terminal-machine-power coupling (distinct from air-gap torque for nonzero stator resistance), initialization, and Jacobians are covered. Nonzero `TENG` is rejected. |
| `ESST4B` | 5,949 | OpenIPSL; PowerDynamics | **Implemented; external trajectory open.** Includes the potential-source rectifier and DYR mapping; UEL/OEL inputs are not yet routed. |
| `GENSAL` + `HYGOV` | 4,312 + 4,351 | OpenIPSL; PowerDynamics; ANDES inventory | **Implemented; external trajectories open.** Both native models have exact DYR mappings, initialization, residual, and analytic-Jacobian coverage; validate the coupled hydro-plant trajectory. |
| `IEEET1` + `SCRX` | 3,105 + 1,825 | OpenIPSL; PowerDynamics; ANDES inventory | **Implemented; external trajectories open.** Native DYR mapping and model-specific SCRX equations are covered; capture OpenIPSL/PowerDynamics trajectories for parity. |
| `REGCA1` + `REECA1` + `REPCA1` | 1,374 + 1,367 + 174 | OpenIPSL; ANDES inventory | **Implemented; validation pending.** The converter, electrical-control, and plant-control components are present with focused renewable-fault coverage; complete case-level and external trajectory validation. |
| Type-3 wind: `WT3G1` + `WT3E1` + `WT3P1` + `WT3T1` | 695 each | `WT3G1`/`WT3E1`: OpenIPSL; historical OpenIPSL `WT12T1` equation lead for `WT3T1`; no exact `WT3P1` source or verified PSS/E positional map | **Partial P1 support.** `WT3G1`/`WT3E1` have dedicated components, DYR mappings, steady-state initialization, and host-Jacobian tests. DYR dispatch now translates `WT3T1` to `WTARA1` plus `WTDS`/`WTDTA1` and `WT3P1` to `WTPTA1`; this is provisional, not verified legacy-model equivalence. Keep the full plant in trajectory validation until those mappings are checked. |
| Texas WECC wind: `WTARA1`, `WTTQA1`, `WTPTA1` | 121 + 121 + 105 | ANDES inventory only | **Implemented; validation pending.** Current WECC wind submodels are available; validate the coupled wind assembly and remaining parameter variants. |
| `EXPIC1` + `ESAC6A` | 1,156 + 813 | GridKit EXPIC1/ESAC6A equation documentation | **Implemented; external trajectories open.** Both now have native GridDyn implementations and exact DYR mappings based on GridKit specifications; ANDES SEXS conversions remain approximations. |
| `ESAC1A` + `ESDC2A` + `GAST` | 718 + 397 + 30 | OpenIPSL (`ESAC1A`/`ESDC2A`/`GAST`); ANDES inventory for `ESDC2A`/`GAST` | **Implemented and merged; external trajectories pending.** ESDC2A/EXDC2 share the DC2A schema and reject nonzero unsupported `Switch`; ESAC1A has its dedicated DYR model and AC1A control-element limits. GAST remains implemented. |
| `USRBUS`/`USRMDL` (`PLNTBU1`, `REAX3BU1`, `REAX4BU1`) | 21 Texas7k records | None; vendor/user-written models | **Blocked external dependency.** DYR parameters are insufficient; obtain the compiled-model equations or an approved equivalent. |

The models with no exact source across the originally assessed libraries were
`EXPIC1`, `ESAC6A`, `WT3P1`, and `WT3T1`, plus the Texas7k user-written model
records. GridKit now supplies equation documentation for EXPIC1 and ESAC6A;
it removes their specification gap but not the need for independent trajectory
validation. An older OpenIPSL `WT12T1` artifact provides a potentially useful
two-mass equation lead labeled “WT3T1,” but its interface is not an exact
PSS/E record mapping. `WT3P1` has no corresponding exact source. Both models
remain P1 because the synthetic cases require the complete Type-3 wind system.
The source uncertainty and representative record shapes are documented in the
[ACTIVSg25k audit](activsg25k-dynamic-investigation.md#wt3p1wt3t1-adapter-and-model-fidelity-status-reviewed-2026-10-12).

## 1. Synchronous machines and induction motors

| OpenIPSL model(s) | GridDyn analogue | Priority / status | Notes |
| ------------------------------------------------------------------------------------ | ------------------------------------------------------------------------------------------------ | -------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| `Machines.PSSE.GENROU` | `GenModelGENROU` | **Implemented; validate** | Native GENROU equations and DYR mapping have initialization and Jacobian coverage. Capture a direct OpenIPSL trajectory. |
| `Machines.PSSE.GENCLS` | `GenModelClassical` | **Implemented; validate** | Standard swing equations, damping, initialization, DYR/RAW parameter transfer, and analytic Jacobians are covered; capture an OpenIPSL trajectory. |
| `Machines.PSAT.Order2`, `Order3`, `Order4`, `Order5_Type1`, `Order5_Type2`, `Order6` | `GenModelClassical`, `GenModel3`, `GenModel4`, `GenModel5`, `GenModel5type2`, `GenModel6/6type2` | **P0 — Existing candidates** | Match each order individually. Equal order does not establish matching stator algebraics, saturation, or initialization. |
| `Machines.PSAT.MotorTypeI`, `MotorTypeIII`, `MotorTypeV` | `MotorLoad3`, `MotorLoad5` | **P1 — Existing candidates** | Audit slip, mechanical torque, stall/protection, and initialization before choosing a mapping. |
| `Machines.PSSE.CIM5`, `CIM6` | `loads::CIM5`, `loads::CIM6` | **Implemented; validate** | Five-state models cover cage types, saturation and torque laws. Motor DYR input remains deferred. Capture external trajectories. |
| `Machines.PSSE.GENSAL` | `GenModelGENSAL` | **Implemented; validate** | Native salient-pole quadratic-saturation equations, controller signals, exact DYR mapping, initialization, and analytic Jacobian tests are present; capture an OpenIPSL trajectory. |
| `Machines.PSSE.GENROE` | `GenModelGENROE` | **Implemented; external trajectory pending** | Dedicated GENROU-equivalent electrical equations with the required exponential saturation, exact DYR mapping, and initialization/residual/Jacobian coverage are present. |
| `Machines.PSSE.GENSAE` | `GenModelGENSAE` | **Implemented; validation pending** | Native salient-pole exponential-saturation model and DYR path are present; retain the distinct saturation law and validate against OpenIPSL/PowerDynamics. |
| `Machines.PSSE.GENTPJ` | `GenModelGENTPJ` | **Implemented; validate** | Type-J saturation, DYR mapping, initialization and Jacobian tests are present. Capture an external trajectory. |
| `Machines.PSSE.Plant` | Generator plus controller attachment | **P1 — Structural extension** | OpenIPSL's replaceable machine/exciter/governor/PSS composition is a good reference for a declarative GridDyn dynamic-plant assembly API. |

For implementation and test details, see the machine notes and the
[ANDES compatibility reference](andes-compatibility.md). Direct OpenIPSL
trajectory comparisons remain open.

## 2. Excitation, limiting, and voltage compensation

| OpenIPSL model(s) | GridDyn analogue | Priority / status | Notes |
| ----------------------------------------------------------------------------- | ---------------------------------------------------------------- | -------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `Controls.PSSE.ES.SEXS` | `ExciterSEXS` | **Implemented; validate** | Compare voltage sensing, lead-lag convention, limits, and field-voltage initialization. |
| `Controls.PSSE.ES.EXST1` | `ExciterEXST1` | **Implemented; validate** | Compare limiter selector behavior and zero-time-constant bypasses. |
| `Controls.PSSE.ES.EXAC1`, `EXAC2` | `ExciterEXAC1`, `ExciterEXAC2` | **Implemented; external trajectory pending** | Native PSS/e mappings, sensed-voltage path, saturation/rectifier loading, zero-`TR`/bypass handling, EXAC1 `TA=0`, limiter roots, and analytic Jacobians are covered; validate against an independent trajectory. |
| `Controls.PSSE.ES.ESDC1A`, `ESDC2A` | `ExciterDC1A`, `ExciterDC2A` | **Mixed — ESDC2A merged** | ESDC2A shares the merged EXDC2/DC2A schema; capture external trajectories. ESDC1A has a reader path; its model-specific trajectory still needs audit. |
| `Controls.PSSE.ES.IEEET1` | `ExciterIEEEtype1` | **Implemented; external trajectory open** | Native Type-1 model and exact DYR mapping are present; retain case-level and external trajectory validation. |
| `Controls.PSSE.ES.IEEET2` | `ExciterIEEEtype2` | **Implemented; validation pending** | Native Type-2 model, `ieeet2` factory alias, exact 14-field PSS/E/OpenIPSL DYR mapping, initialization, residual, and analytic-Jacobian coverage are present. Capture an external OpenIPSL trajectory and audit unsupported parameter modes. |
| `Controls.CGMES.ES.ExcSEXS` | `ExciterSEXS` | **P1 — Existing candidate** | Validate the CGMES signal and parameter conventions separately from the PSS/e wrapper. |
| `Controls.PSSE.ES.ESST4B` | `ExciterESST4B` | **Implemented; validate** | Native PI/lag/rectifier equations, OpenIPSL bounded-integrator limits, DYR mapping, initialization, and analytic Jacobians are covered. UEL/OEL routing and an external trajectory remain. |
| `Controls.PSSE.ES.AC7B`, `AC8B`, `ESST1A` | `ExciterAC7B`, `ExciterAC8B`, `ExciterESST1A` | **Implemented; validation pending** | Native classes and DYR reader paths are present; complete external trajectory and case-variant checks. |
| Legacy PSS/E `ESAC8B` (OPAL-RT reference) | `ExciterESAC8B` | **Implemented; external trajectory pending** | Dedicated 15-field model with KA before TA, unbounded PID integral, bounded regulator, quadratic saturation and zero-value initialization conventions and a warned DYD `def` reference profile. It is distinct from OpenIPSL AC8B. See [model notes](wsieg1-wehgov-esac8b-models.md). |
| `Controls.PSSE.ES.ESAC2A` | `ExciterESAC2A` | **Implemented; external trajectory pending** | Native OpenIPSL equations, moving field ceiling, saturation/rectifier, bypasses, DYR/explicit DYD, analytic Jacobians, partitioned equations, and limiter tests. Absolute UEL/OEL selectors require compatible sources; general PSLF variants are unsupported. See [model notes](pss2b-esac2a-models.md). |
| `Controls.PSSE.ES.ESST2A` | `ExciterESST2A` | **Implemented; external trajectory pending** | Native compound-source equations, OEL summation, optional absolute UEL selector, TR/TA bypasses, compact 13-value DYR/explicit DYD validation, analytic Jacobians, and coupled partitioned/limiter tests. General PSLF variants and additive UEL takeover are unsupported. See [model notes](esst2a-model.md). |
| `Controls.PSSE.ES.DC4B` | No exact model | **P2 - New model** | Source-backed transmission exciter candidate. |
| `Controls.PSSE.ES.IEEEX1` | `ExciterIEEEX1` | **Implemented; external trajectory pending** | Supports its exact PSS/E DYR schema, zero-`TB` direct path, lead-lag path, saturation, and internal consistency checks. GridDyn follows ANDES/PSS/E terminal-voltage-scaled regulator bounds rather than OpenIPSL's constant bounds, and preserves a supplied zero `KE` rather than applying OpenIPSL's initialization substitution. |
| `Controls.PSSE.ES.ST5B` | `ExciterST5B` | **Implemented; external trajectory pending** | Native three-path regulator, bounded lead-lags, actual-terminal field limits, limiter routes and strict DYR/compact DYD schemas. Parameter-free DYD defaults use OpenIPSL values with an import diagnostic. Selector wiring and second-stage limiter constants follow the NEPLAN diagram rather than the inconsistencies in the pinned OpenIPSL source; see [model notes](rheostat-st5b-models.md). |
| `Controls.PSSE.ES.URST5T`, `EXNI`, `EXBAS`, `ESURRY` | No exact models | **P2 - New models** | Add these after the common AC/DC exciter blocks are established; do not alias them to similarly named implemented exciters. |
| PSS/e `EXPIC1`, `ESAC5A`, `ESAC6A`, `SCRX` | `ExciterEXPIC1`, `ExciterESAC5A`, `ExciterESAC6A`, `ExciterSCRX` | **Implemented; validate** | Native GridDyn implementations and exact DYR mappings are present. Capture independent external trajectories; do not use ANDES's documented approximate SEXS conversions as exact support. |
| `Controls.PSSE.OEL.OEL`, `Controls.PSSE.UEL.MNLEX2` | Generic `ExcitationLimiter`; native `ExcitationLimiterMNLEX2` | **MNLEX2 native; external validation open** | MNLEX2 circular P-Q limit, lag, and rate feedback use the optional UEL route. Exact seven-field DYR import and EXST1/EXAC1/ESST1A additive UEL routes are present; see [model notes](ieeeg3-wpidhy-mnlex2-models.md). Its machine-base P/Q convention and trajectory still need comparison with an OpenIPSL run. The distinct OpenIPSL OEL model remains unimplemented. |
| `Controls.PSSE.COMP.IEEEVC` | `VoltageCompensatorIeeeVC` | **Implemented; external trajectory pending** | Native terminal-current compensation is connected to the dynamic-generator exciter input path. Validate the compensated-voltage convention and machine-signal mapping against OpenIPSL/ANDES. |
| PSAT `AVRTypeI/II/III`, `OEL`, `FieldCurrent`; Simulink excitation/OEL blocks | Existing exciters are only candidates | **P2 — Existing candidates / new blocks** | Treat the PSAT and Simulink families as separate equations, not aliases of PSS/e names. |

## 3. Turbine-governors and power-system stabilizers

| OpenIPSL model(s) | GridDyn analogue | Priority / status | Notes |
| ---------------------------------------------------------------------------------------------- | ----------------------------------------------------------- | -------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `Controls.PSSE.TG.TGOV1` | `GovernorTgov1` | **Implemented; validate** | GridDyn already has DYR-order, limiter, initialization, Jacobian, and isolated-trajectory coverage; make it the first OpenIPSL governor comparison. |
| `Controls.PSSE.TG.IEEEG1` | `GovernorIeeeG1` | **P0 — Existing candidate** | Compare lead/lag ordering, turbine fractions, rate/position limits, and multi-machine attachment. |
| `Controls.PSSE.PSS.IEEEST` | `StabilizerIEEEST` | **P0 — Existing candidate** | Test zero-time-constant bypasses, filters, lead-lag states, and output limits. |
| `Controls.PSSE.TG.HYGOV` | `GovernorHygov` | **Implemented; validate** | Native temporary-droop lead, gate rate/position limits, servo, nonlinear water-column equations, DYR mapping, initialization, and analytic Jacobians are covered. Capture an OpenIPSL trajectory. |
| `Controls.PSSE.TG.IEESGO` | `GovernorReheat` | **Implemented; external trajectory pending** | The merged five-state PSS/e realization includes its DYR mapping, initialization, residual, analytic Jacobian, valve limit, and steam-chest/reheater/crossover stages. Capture an OpenIPSL trajectory before claiming external parity. |
| `Controls.PSSE.TG.GGOV1` | `GovernorGgov1` | **Implemented; validate** | Native selectable-droop, PID, limiter, valve, turbine, temperature, and damping paths are covered. `TENG != 0` is rejected; `TRATE/RUP/RDOWN` are retained but unused as in OpenIPSL. |
| `Controls.PSSE.TG.GAST` | `GovernorGast` | **Implemented; external trajectory open** | OpenIPSL/ANDES/GridKit equations, initialization, low-value selector, valve anti-windup, time floors, DYR mapping, and analytic Jacobians are covered. |
| `Controls.PSSE.TG.IEEEG2` | `GovernorIeeeG2` | **Implemented; external trajectory pending** | Native OpenIPSL-aligned lead/lag, limiter, and water-starting-time equations are available with DYR/DYD attachment and analytic-Jacobian tests. Capture an independent trajectory and validate zero-time-constant variants. |
| `Controls.PSSE.TG.WPIDHY`; PSAT `TGTypeIII` | `GovernorWpidHy`; `GovernorIeeeG3` | **Implemented; external trajectory pending** | PSS/E WPIDHY and IEEEG3 DYR mapping, machine electrical feedback, gate/turbine equations, and analytic Jacobians. Two unordered WPIDHY curves remain rejected. See [model notes](ieeeg3-wpidhy-mnlex2-models.md). |
| `Controls.PSSE.TG.WSIEG1`, `WEHGOV` | `GovernorWsieg1`, `GovernorWehgov` | **Implemented; external trajectory pending** | Explicit DYR/DYD lists, native steam/hydro equations, initialization, limiter behavior and analytic Jacobians. WSIEG1 retains raw HP/LP fractions; WEHGOV uses full supplied curves. WSIEG1 backlash and settled WEHGOV shutdown/restart are implemented; explicit DYD `def` profiles use warned reference parameters; verified vendor defaults and independent trajectories remain open. See [model notes](wsieg1-wehgov-esac8b-models.md). |
| `Controls.PSSE.TG.GGOV1DU`, `DEGOV` | No exact models | **P2 - New models** | Add these specialized variants after validating the reusable GGOV1 paths. |
| `Controls.PSSE.TG.ConstantPower`; PSAT `TGTypeI–VI`; CGMES `GovHydroIEEE0`; Simulink TG blocks | Basic/reheat/hydro classes are candidates | **P2 — Existing candidates / new models** | Establish whether a GridDyn governor can expose the reference and mechanical-power ports required by each family. |
| `Controls.PSSE.PSS.PSS2A`, `IEE2ST`, `STAB3` | `StabilizerPss2a`, `StabilizerIee2st`, `StabilizerStab3` | **Implemented; external trajectory pending** | Native OpenIPSL-aligned equations, DYR/DYD mapping, initialization, zero-time bypasses where applicable, output limiting, and analytic-Jacobian checks are present. Remote BUSR/mode-6 signal routing and independent trajectories remain open. |
| `Controls.PSSE.PSS.PSS2B` | `StabilizerPss2b` | **Implemented; external trajectory pending** | Input limits, configurable M/N ramp tracking, three lead-lags, terminal electrical power, DYR/explicit DYD, and DAE/partitioned Jacobian tests. Local subset: modes 1/2 both use speed; mode 4 is mechanical-power deviation only. Remote BUSR and mode 6 are rejected; general PSLF variants are unsupported. See [model notes](pss2b-esac2a-models.md). |
| `Controls.PSSE.PSS.STAB2A` | `StabilizerStab2a` | **Implemented; external trajectory pending** | Native six-filter equations, terminal-power routing, DYR/compact DYD mapping, exact zero-time branches, initialization, limiter events, and analytic Jacobians are covered. See [STAB2A model notes](stab2a-model.md). |
| `Controls.PSSE.PSS.STABNI`, `STBSVC` | No exact model | **P2 - New models** | Add source-specific dynamics and signal routes. |
| PSAT `PSSTypeI/II/III`; Simulink PSS; `DisabledPSS` | `StabilizerIEEEST` / `StabilizerST2CUT` are only candidates | **P2 — Existing candidates / new blocks** | Keep the source-family semantics explicit. `DisabledPSS` is mainly a plant-assembly behavior. |

## 4. Renewable, inverter, wind, solar, and storage models

This is the principal new high-value OpenIPSL family. GridDyn's `GenModelInverter` is not an implementation of these models; a reusable positive-sequence converter/current-controller interface is the prerequisite.

| OpenIPSL model(s) | GridDyn analogue | Priority / status | Notes |
| --------------------------------------------------------------------------------------------------- | --------------------------------------------------- | -------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| `Renewables.PSSE.InverterInterface.REGCA1` | `REGCA1` converter | **Implemented; validation pending** | Native converter, current limits, low-voltage logic, exact DYR mapping, and renewable-host integration are present; complete external and case-level trajectory validation. |
| `Renewables.PSSE.ElectricalController.REECA1`, `REECB1`, `REECCU1` | `REECA1`, `REECB1`, `REECC1` | **Implemented; validation pending** | The DYR reader maps `REECCU1`/`REECC1` to the native `REECC1` model. It extends the REECA1 controls with SOC/charge-discharge behavior; verify the source-model parameter mapping and compare an external storage trajectory. |
| `Renewables.PSSE.PlantController.REPCA1` | `REPCA1` plant controller | **Implemented; validation pending** | Native plant-level voltage/reactive control and local `Fflag=1` active-power/frequency response are present in the DYR path; remote/monitored-line measurements remain unsupported. |
| `Renewables.PSSE.Wind`, `PV`, `BESS` | Renewable wind models; `REECC1`, `ESD1` | **Aggregate storage models implemented; validation pending** | `REECC1` supplies REEC_C SOC behavior and accepts `REECC1`/`REECCU1` DYR names; `ESD1` is available through ANDES JSON without a PSS/E DYR path. These aggregate stability models do not model cell electrochemistry; external storage trajectory validation remains open. |
| `Renewables.PSSE.WindDriveTrain.WTDTA1` | `WTDTA1` and current WECC wind components | **Implemented; validation pending** | Current `WTDTA1`, `WTARA1`, `WTPTA1`, `WTTQA1`, and related wind components are available; validate coupled mechanical/electrical behavior and variants. |
| `Renewables.PSSE.AddOnBlocks.IrradianceToPower` | `FileLoad`-like signal sources only | **P2 — Structural extension** | Define time-series/irradiance input policy and clipping before adding PV availability behavior. |
| `Wind.PSSE.WT3G*`, `WT4G*`; PSAT type-3; GE type-3 | `WT3G1`, `WT3E1`, `WT4G1`, `WT4E1` | **P1 — Type-3 adapter/source validation; P2 — other families** | Dedicated Type-3 electrical (`WT3G1`/`WT3E1`) and Type-4 full-converter (`WT4G1`/`WT4E1`) pairs have renewable-component and DYR paths. `WT3P1`/`WT3T1` records translate to existing wind components, but the mappings are provisional; validate them against authoritative equations. Keep other vendor/standard families P2 and map them to reusable components rather than a monolithic generator class. |
| PSAT constant-PQ PV; PowerFactory WECC `PVD1`; PowerFactory DIgSILENT PV plant/array/control models | `PVD1` aggregate converter; no detailed array model | **PVD1 implemented; broader PV models remain P2** | Native `PVD1` equations and ANDES JSON import exist; no PSS/E DYR mapping is provided. Validate its parameter variants and external trajectories. Detailed PV-array/DC-link models may be outside phasor-time-domain scope. |
| `VSD.Generic.AC2DCandDC2AC`, `VoltsHertzController` | No exact model | **P3 — Structural extension** | Cross-domain power-electronics models require a justified phasor/DC coupling contract and may be better isolated through FMI first. |

## 5. Loads

| OpenIPSL model(s) | GridDyn analogue | Priority / status | Notes |
| ---------------------------------------------------------------------------- | --------------------------------------------------- | ----------------------------- | ----------------------------------------------------------------------------------------------------------------------------------- |
| PSAT `PQ`, `ZIP`, `ZIP_ExtInput` | `ZipLoad` | **P0 — Existing candidate** | Start with constant-P/Q and static ZIP coefficients; separately validate external-input semantics. |
| PSAT `FrequencyDependent` | `FDepLoad` / `FrequencySensitiveLoad` | **P0 — Existing candidate** | Compare frequency reference, exponent/damping signs, and voltage dependence. |
| PSAT `VoltageDependent` | `ExponentialLoad` | **P1 — Existing candidate** | Verify the exponent, base, and low-voltage behavior. |
| PSAT `Mixed` | `AggregateLoad` is a candidate | **P1 — Existing candidate** | Match composition, initialization, and contribution reporting. |
| PSAT `ExponentialRecovery`, `ThermostaticallyControlled` | No exact model | **P1/P2 — New models** | Exponential recovery is **P1** for long-term voltage studies; thermostatic load is **P2** and needs switching/population semantics. |
| PSAT `PQvar`; PSS/e `Load`, `Load_switch`, `Load_variation`, `Load_ExtInput` | `RampLoad`, `FileLoad`, `SourceLoad` are candidates | **P2 — Structural extension** | Define event, interpolation, and externally driven-input semantics; do not equate time-series behavior with a static load. |
| Noise injections | No exact model | **P3 — New capability** | Requires a reproducible stochastic process, seed management, and solver-compatible noise policy. |

## 6. FACTS, branches, shunts, events, and measurements

| OpenIPSL model(s) | GridDyn analogue | Priority / status | Notes |
| ------------------------------------------------------------------------------------------------------------------ | ------------------------------------------------------------------------ | ------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------- |
| PSS/e `CSVGN1` | `GenModelCSVGN1` machine-model interface; controlled shunt behavior | **Implemented; P1 validation** | Native DYR mapping and model regression exist. Validate against an external PSS/E trajectory and confirm high-side voltage / `VOTHSG` handling. |
| PSS/e `SVC`; PSAT `STATCOM` | `Svd` / `VSCShunt` are candidates | **P1/P2 — New models** | Add the SVC controlled-susceptance interface and limits; STATCOM and its converter current/limit controls are **P2**. |
| PSAT `TCSC` | No exact model | **P2 — New model** | Add thyristor firing/reactance control and series-compensation limits. |
| `Branches.Generic.ULTC`, PSAT `ULTC_VoltageControl`, Simulink `LTC` | `AdjustableTransformer` is a building block | **P1 — Structural extension** | Add discrete tap position, deadband, delay, and event/root behavior. |
| `Branches.PSAT.PhaseShiftingTransformer` | Existing transformer links are candidates | **P2 — Structural extension** | Add controlled phase-shift logic after tap-control infrastructure exists. |
| `Branches.PSSE/PSAT.TwoWindingTransformer`, PSAT `ThreeWindingTransformer`, `PwLine`, fixed shunts/capacitor banks | `AcLine`, transformer links, `ThreeWindingTransformer`, `ZipLoad` shunts | **P0/P1 — Existing candidates** | Fixed network equivalents are **P0** base-conversion checks; switched/modified capacitor-bank controls are **P1** event/control work. |
| `Events.Breaker`, `PwFault`, `PwFaultPQ` | breakers, fault/event infrastructure, control relays | **P1 — Structural extension** | Validate fault formulation, event time, clearing, and topology-update semantics. |
| `Sensors.PwVoltage`, `PwCurrent`, `SoftPMU` | sensors, `Pmu`, bus/relay measurements | **P2 — Structural extension** | Establish phasor, filter, frequency, and reporting-time convention. |
| Voltage/current source models | `SourceLoad` is only a partial analogue | **P2 — New interface** | Add controlled-source injection only where required by validation cases. |

## 7. Three-phase and mono/tri models

OpenIPSL now contains three-phase buses, 1/2/3-phase lines, transformers and connection variants, capacitor banks, static/dynamic wye/delta loads, and mono/tri coupling models. GridDyn has some three-phase load support, but no matching unbalanced three-phase network, transformer-connection, or sequence/phase interface.

| OpenIPSL family | Priority / status | Required GridDyn work |
| --------------------------------------------------------------------- | ---------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------ |
| `ThreePhase.Buses`, `Branches.Lines`, `Branches.Transformer`, `Banks` | **P3 — Architectural** | A multi-conductor unbalanced network formulation, phase-voltage/current connectors, and compatible sparse/Jacobian infrastructure. |
| `ThreePhase.Loads` static and dynamic wye/delta models | **P3 — Architectural** | Correct phase/neutral and delta coupling; existing `ThreePhaseLoad` is not sufficient evidence of equivalence. |
| `ThreePhase.Branches.MonoTri` | **P3 — Architectural** | A defined positive-sequence to three-phase/sequence coupling boundary, including transformer vector groups and zero/negative-sequence treatment. |

## Validation policy

For each mapping, retain a minimized OpenIPSL case and CSV/JSON reference data in the GridDyn test tree. Record the OpenIPSL commit, Modelica compiler/version, solver settings, source checksum, event definition, variable names/units, sampling times, and per-signal tolerances. Regular C++ tests must consume the checked-in reference; they must not require a Modelica toolchain.

Compare in this order:

1. **Equation audit:** parameters, inputs/outputs, bases, signs, limits, and discontinuities.
2. **Initialization:** all dynamic and selected algebraic states at time zero.
3. **Equilibrium:** no-disturbance run with bounded drift.
4. **Trajectory:** common-time samples through a small step and a cleared network event; verify event times separately.

Solver differences can justify reviewed numeric tolerance. They do not justify a different limiter transition, event sequence, or post-event equilibrium.

## Immediate next actions

1. Capture direct OpenIPSL trajectories for implemented conventional machines,
   governors and exciters, including coupled GENSAL/HYGOV and GENSAL/ESST4B cases.
2. Compare the implemented renewable converter, electrical, plant and wind
   components as complete plants. Check provisional `WT3P1` and `WT3T1` mappings
   against authoritative PSS/e definitions before claiming equivalence.
3. Validate implemented transmission-side models and prioritize remaining
   source-backed stabilizer and limiter gaps using the demand overlay.
4. Defer three-phase, mono/tri and VSD work until the required network and
   cross-domain interfaces are in scope.
