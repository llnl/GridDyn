# GridDyn model consistency review (Dec 2026)

Scope: models added or reworked from about #253 through #339 (exciters, governors, stabilizers,
excitation limiters, renewables, loads, genmodels, Shaft5, LccDcLine, relays), plus the shared
helpers they depend on. This was a static read of the code: nothing was built or simulated.

Tags: **[V]** = I re-checked it in the code myself. **[R]** = a subagent reported it with file:line
evidence and I did not re-check it. **[I]** = inferred, not traced.

---

## 1. Summary

1. **The new "Signal + evaluateBlocks()" approach works and is the right direction, but it
   exists as three forks.** `ExciterBlockDynamics`, `GovernorBlockDynamics` and `LimiterDynamics`
   share about 80% of their code (residual, derivative, algebraicUpdate, Jacobian writer). They
   differ, often by accident, in integrator, step limit, root handling and clamp convention.
   Unify the DAE core first; most of the other recommendations depend on it.
2. **The helper layer is only half adopted.** About 21 hand-rolled exciters, about 15 scalar
   governors, every stabilizer and every renewable still hand-write Jacobians. Nine exciters and
   five stabilizers each define their own private gradient struct (`Evaluation`, `LinearValue`)
   that re-implements `signal_math::Signal`. 14 renewables carry their own finite-difference
   Jacobian, with 4 different step conventions.
3. **GridBlock sub-objects are generally not a behaviour-preserving substitute.** Block limiters
   add algebraic states and release with `resetLevel` hysteresis, and `ANTI_WINDUP_LIMITS` is
   declared but never implemented. The effective reusable unit is the stateless kernel
   (`LeadLagKernel`), not `GridBlock`. Section 5 lists the few safe cases.
4. **The review found several real bugs (section 2).** Most sit in explicit `timestep()` paths,
   inherited overrides, unit declarations and port maps.

---

## 2. Bugs found along the way

| #   | Issue                                                                                                                                                                                                                                                                                                                           | Where                                                                                                                                                      | Tag                                |
| --- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------- | ---------------------------------- |
| B1  | `ElectronicLoad` minimum-voltage memory (which drives partial recovery) and `MotorDLoad` contactor/inverse-time stall logic are updated **only in `timestep()`**. In `simulation/`, `timestep()` is called only from power flow and init recovery, so this behaviour very likely never happens in IDA dynamic runs.             | `loads/ElectronicLoad.cpp:188-201`, `loads/MotorDLoad.cpp:937-944`; `simulation/gridDynPowerFlow.cpp:1106,1139`, `DynamicInitialConditionRecovery.cpp:207` | V                                  |
| B2  | IEEEG2 and Reheat (IEESGO) do not override `timestep`, so they inherit `Governor::timestep`. That steps the `cb`/`dbb`/`delay` sub-blocks, which these models never add because they set the IGNORE_* flags. Their own states are never advanced.                                                                               | `governors/Governor.cpp:287-293`, `GovernorIeeeG2.cpp:33-35`, `GovernorReheat.cpp:35-37`                                                                   | V                                  |
| B3  | SteamNR/SteamTCSR inherit `GovernorIeeeSimple::timestep`. It calls the qualified `GovernorIeeeSimple::derivative` and integrates `m_state[0..1]`, but in SteamNR `m_state[0]` is the algebraic output (1 alg + 3 diff states). It also contains an empty `if (POWER_LIMITED) {}` branch and never clamps at Pmin.               | `governors/GovernorIeeeSimple.cpp:145-161`, `GovernorSteamNR.cpp:38-39`                                                                                    | V                                  |
| B4  | DC1A, DC2A and IEEEtype2 inherit `ExciterIEEEtype1::timestep`. It integrates states 0–2, and state 3 only when `Tr>0`. DC1A has 4 or 5 states, so either `rf` or `vmeas` is never integrated. IEEEtype2's state 3 depends on an unrelated `Tr`. SEXS and the base Exciter have no timestep at all, so their states stay frozen. | `exciters/ExciterIEEEtype1.cpp:161-172`, `ExciterDC1A.cpp:83`, `ExciterIEEEtype2.cpp:53`                                                                   | V (inheritance and code), R (SEXS) |
| B5  | `ExciterIEEEtype2::rootTest` reads states through `getAlgOffset`, but the model has only differential states. IEEEtype1 correctly uses `getDiffOffset`.                                                                                                                                                                         | `exciters/ExciterIEEEtype2.cpp:197`                                                                                                                        | V                                  |
| B6  | ESST3A and ESST4B register `thetap` as `units::rad` but pass it to `computeRectifierData(..., thetaDegrees, ...)`. A plain number works. A value given with an explicit unit (e.g. "30 deg") is converted to 0.52 and then used as 0.52°. EXST3 correctly uses `units::deg`.                                                    | `exciters/ExciterESST3A.cpp:73,266`, `ExciterESST4B.cpp:65,225`, `StaticExciterRectifier.cpp:41-44`                                                        | V                                  |
| B7  | REECA1E/REECA1G: `set("qflag"/"vflag")` runs `REECA1::updateInputSize()` (4 + …), but the subclass only restores 7/6 inputs on `pflag`. Also, cascaded mode reads Q feedback from `inputs[4]`, while REECA1E's speed map places generator speed at index 4.                                                                     | `renewables/REECA1.cpp:561-565,680-682,799-805`, `REECA1E.cpp:25-45,100-102`                                                                               | V                                  |
| B8  | EXAC4 freezes `vref0` at init and ignores later `Vref`, `Vset` and `Vss` changes. ESST3A and ESST4B ignore the `Vset` input.                                                                                                                                                                                                    | `exciters/ExciterEXAC4.cpp:129,142`; `ExciterESST3A.cpp:271`, `ExciterESST4B.cpp:279`                                                                      | V (EXAC4), R                       |
| B9  | WT3E1 registers, clones and validates about 15 parameters (Tfv, Tfp, Xc, Qmx/Qmn, Vmincl/Vmaxcl, Tv, Tp, Fn, Wp*, varflg) that its equations never use. WT4E1 has a similar gap, and its `Tiq` is used but cannot be set.                                                                                                       | `renewables/WT3E1.cpp:67-107,271-301`, `WT4E1.cpp:58-93,270`                                                                                               | R                                  |
| B10 | HYGOVDB disables all limiter roots that its parent HYGOV uses, and re-implements the parent's gate and head helpers inline.                                                                                                                                                                                                     | `governors/GovernorHygovDB.cpp:93-95,214-233`                                                                                                              | R                                  |
| B11 | `ExciterESAC1A::clone` runs EXAC1's clone twice. `ExciterDC1A::clone` hand-rolls `cloneBase`, drops the name, and for foreign types falls back to `Exciter::clone`, which skips IEEEtype1's fields.                                                                                                                             | `exciters/ExciterESAC1A.cpp:31,35`, `ExciterDC1A.cpp:61-77`                                                                                                | R                                  |
| B12 | The EXAC2 inline FEX copy uses `<= 0.75`, while `StaticExciterRectifier` uses `< 0.75` (boundary mismatch).                                                                                                                                                                                                                     | `exciters/ExciterEXAC2.cpp:107-118`, `StaticExciterRectifier.cpp:24`                                                                                       | R                                  |
| B13 | Copy-paste messages: "REECC1" inside REECA1, and "WT3P1" inside WTPTA1.                                                                                                                                                                                                                                                         | `renewables/REECA1.cpp:987`, `WTPTA1.cpp:172,177`                                                                                                          | R                                  |
| B14 | `mLimitDirection` (exciter template) and `directions` (governor template) are private and not registered as local states. As a result, models on the templates can't expose or checkpoint their limiter branch, while the hand-rolled models can.                                                                               | `exciters/ExciterBlockDynamics.h:387`, `governors/GovernorBlockDynamics.h:391`                                                                             | V                                  |
| B15 | `(time - prevTime) * rate` multiplies a fixed-point `CoreTime` by a double, so the result is truncated to nanosecond ticks before it is added to the state. Found by the new explicit-step test.                                                                                                                                | `governors/GovernorTG2.cpp:198`, `exciters/ExciterESAC2A.cpp:498`                                                                                          | V                                  |

**Fix status:**

- **Fixed:** B2, B3, B4, B5 and B15. A regression test now covers them:
  `test/componentTests/testExplicitTimestep.cpp`. For every factory-registered governor and
  exciter, it checks that one short `timestep()` matches h·`derivative()`.
  - B3 fix: `GovernorIeeeSimple` gains `valveDemandRate()` and `updateExplicitOutputs()` hooks,
    which SteamNR and SteamTCSR now use.
  - B4 fix: the Exciter base class now provides an Euler `timestep()` followed by `rootCheck()`.
- **B1 fixed (periodic mode):** both models now sample their latches through `updateA` at a
  default half-cycle period during dynamic runs.
  - `ElectronicLoad` updates the minimum-voltage hold. This update is already continuous.
  - `MotorDLoad` uses a play-operator contactor, so a sampled update keeps the residual
    continuous. A completed inverse-time stall is held pending and then applied through a new
    root, so the solver resets.
  - Design note covering the accepted-step and root-driven alternatives:
    [Load protection latch updates](load-protection-latch-updates.md).
- **Found while testing B1, also fixed:** a stalled Motor D load whose source voltage steps from
  0.45 to 1.0 pu made IDA fail, because the initial-condition solve converged to the zero-voltage
  solution. `GridBus` now requests fault-reset voltage seeding on any voltage increase during
  dynamics. `dynamicDAE` now copies the final solver state back to the components when a run
  returns, so a run that ends at an event hands correct values to the next run.

**Theme:** explicit `timestep()` behaviour is untested and drifts from the DAE equations. A test
that, for each registered model, compares one `timestep()` step against integrating
`derivative()` would catch B2–B4 and future regressions of the same kind.

---

## 3. Shared infrastructure: what to extract

### 3.1 Unify the three block-dynamics templates [V]

The residual, derivative, algebraicUpdate and Jacobian writer are essentially identical in
`exciters/ExciterBlockDynamics.h:76-154`, `governors/GovernorBlockDynamics.h:153-236` and
`limiters/LimiterDynamics.h:111-189`. `GovernorSignalHelper.h:87-121` has a fourth copy
(`writeJacobian`).

The real differences, which a unified template should take as parameters:

| Aspect                       | Exciter                                       | Governor                                                          | Limiter                                                                                  |
| ---------------------------- | --------------------------------------------- | ----------------------------------------------------------------- | ---------------------------------------------------------------------------------------- |
| Outputs                      | 1                                             | `O`                                                               | 1                                                                                        |
| Inputs                       | `exciterInputCount`                           | 3 (hard-coded)                                                    | `excitationLimiterInputCount`                                                            |
| Bounds                       | `Signal`-valued plus `mVariableLimit`         | `double`                                                          | none (rate freeze inside `limitedRate`)                                                  |
| Roots                        | 1 per state; `rootTrigger` honours `rootMask` | 1 per state; `rootTrigger` ignores the mask and calls `rootCheck` | none                                                                                     |
| Latch threshold              | `rate >= -1e-8`                               | `rate >= 0`                                                       | n/a                                                                                      |
| `rootCheck` writes `m_state` | only on release                               | whenever latched, even when evaluating solver `StateData`         | n/a                                                                                      |
| Explicit integrator          | Heun plus projection                          | RK4                                                               | none (each model hand-writes Euler: OEL3C, UEL1, UEL2C, with inconsistent post-clamping) |
| Default step cap             | 0.05 s                                        | 0.02 s                                                            | n/a                                                                                      |
| Init publish                 | `Vref`                                        | `{Pset, Pset}`                                                    | n/a                                                                                      |

**Recommendation:** use one `detail::BlockDae<Base, N, Inputs, Outputs>`, with an anti-windup
policy (`None` / `RateFreeze` / `RootLatched<ScalarBounds|SignalBounds>`) and an integrator policy
(`Euler` / `Heun` / `RK4`).

- Low risk: moving the DAE core keeps residuals and Jacobians identical.
- Behaviour change: switching limiters to root-latched, or changing a family's integrator,
  changes results and needs regression baselines.
- Template features several models need before they can migrate:
  - a fixed root count separate from N, plus a hook for extra roots (Wehgov, Wsieg1, OEL3C and
    StaticExciterDynamics already do this by hand);
  - an active-state mask for optional or bypassed states (IeeeG3, REECA1, stabilizers);
  - a time argument for time-dependent logic (Tgov3 fast valving, OEL4C);
  - a second algebraic output (EXAC1, ESST3A static branch).

### 3.2 Consolidate `SignalMath.h` [V]

Signal operations are scattered and duplicated:

- governors: `product` and `quotient`, with 3 inputs hard-coded and a "hydro governor" error
  message (`GovernorBlockDynamics.h:93-119`). `product` duplicates `multiplySignals`, which
  Gast2A already uses.
- exciters: `divideSignals`, `sqrtSignal`, two `clampSignal` overloads, `boundedSignal`
  (`ExciterSignalHelper.h`, `ExciterBlockDynamics.h:22-40`).
- limiters: `power`, `reciprocal`, `magnitude`, `clamp`, `limitedRate` (`LimiterDynamics.h:41-88`).
- GENTPJ: a private `Dual` type with div, sqrt, sin and cos (`genmodels/GenModelGENTPJ.cpp:30-102`).

Move these into `signal_math`: divide, sqrt, pow, reciprocal, hypot, sin/cos, clamp, and min/max
selectors. Also add the kernel helpers from 3.3.

**Clamp boundary conventions differ, so pick one and document it:**

- exciter `clampSignal` and governor `clamp` give the saturated derivative at `value <= lower`;
- exciter `boundedSignal` and limiter `clamp` give the interior derivative at the lower bound
  (`<`).

### 3.3 Signal-aware stateless kernels

`LeadLagKernel` (`blocks/LeadLag.h`) is the correct pattern. It is used only by EXAC1, TGOV1 and
Hydro. The kernels below should get `Signal` overloads; the copies they would replace are listed
per kernel.

- **Lead-lag** [R]:
  - exciters: DC1A (4 copies), DC2A, IEEEX1, ESST1A, ESST3A, EXST1, EXAC4, AC3, Compound, EXST3,
    IEEEX2, ST7B, ESAC2A;
  - governors: Tgov1Variants, Reheat, IeeeG2;
  - stabilizers: IEEEST, IEE2ST, ST2CUT, which are bit-identical to the kernel with K=1;
  - renewables and limiters: REPCA1, REPCB, UEL1, UEL2C;
  - genmodels: CSVGN1.

  `exciters/ExciterLegacyVariants.cpp:58-119` already has `lag`/`leadLag`/`regulator`/`washout`
  Signal helpers in an anonymous namespace. Promote these.

- **Washout** [R]: IEEEST, ST2CUT, IEE2ST, STAB1, STAB2A.
- **Deadband** [R]:
  - 3 governor styles: TG2 return-to-zero, Tgov1Variants/HygovDB no-step (identical code), and
    Wsieg1 step plus backlash;
  - 6 renewable copies (REECA1, REPCA1 ×2, REPCB, DistributedConverter ×2, EPCGEN).
- **PI with non-windup (conditional integration)** [R]: REPCA1, REPCB, WTPTA1, WTTQA1, OEL4C,
  `limitedRate`.
- **P/Q-priority current limit** [R]: REECA1 (×2), WT4E1, DistributedConverter.
- **Hydro penstock head (q/g)² with regularized gate** [R]: Hygov, Hygov4, HygovDB (scalar,
  hand-derived), Wehgov (Signal).
- **Threshold-plus-delay protection latch** [R]: MotorDLoad (4 timers) duplicates
  `MotorProtectionGroups`, and `WECCMotor3::ProtectionParameters` duplicates
  `MotorProtectionGroups::Stage`. The trip semantics differ (crossing direction vs level
  re-check), so the shared latch needs that as a policy.
- **Reference summing junction** (Vref+vBias−1+Vset+Vss±UEL/OEL) [R]: written out in about 20
  exciters. `ExciterLegacyVariants.cpp:42-56` already has a template.

### 3.4 Numerical Jacobian helper (renewables) [R]

There are 14 near-identical finite-difference Jacobians using 4 conventions: central 1e-6,
forward 1e-6, forward 1e-7, and relative 1e-7·max(1,|x|). They also disagree on whether
`kNullVal` inputs are perturbed. LccDcLine has another copy.

- Short term: one `fdJacobian(...)` helper removes about 600 lines with no behaviour change if
  each model keeps its convention.
- Long term: models already shaped like `evaluate(inputs, states) → {outputs, rates}` (REPCB,
  EPCGEN, DistributedConverter, GridFormingConverter, WT*E1/G1) can move to the unified template
  and get analytic Jacobians.

### 3.5 Exciter-specific [R]

- **Rectifier inversion** (Efd = VE·FEX(Kc·If/VE)) is implemented 6 ways (Newton in
  EXAC1/EXAC2/ESAC6A, candidate enumeration in AC7B/AC8B, bisection in AC3). The V_FE ceiling solve
  adds 3 more copies. Move both into `StaticExciterRectifier`.
- **RectifierData → Signal conversion** has 7 copies, and the machine-signal validation loop has
  7 copies. `finiteMachineSignal` is defined 6 times. `integrationBlocked` is duplicated in ESST4B.
- **Saturation:** the "disabled" rule differs between models (Se2==0, Se1==0, or both). Several
  models bypass `utilities::Saturation` with inline A·e^{Bx} (IEEEtype2 ×4, IEEEtype1, IEEEX2,
  ESAC8B) because `Saturation::EXPONENTIAL` is B·x^A. Add the missing type, then migrate.
  ESAC6A and EXPIC1 fit SE differently from the others; check this against the reference.
- **Second solver engine:** AC7B, AC8B, ESAC2A, ESAC5A, ESAC6A, ESST2A, EXPIC1, IEEET3 and SCRX
  each define a private `Evaluation` struct with near-identical assembly loops (AC7B vs AC8B is
  about 290 diff lines). These are the cheapest exciters to port to the template, at an estimated
  2.5–3k lines saved overall [I].

### 3.6 Stabilizer base [R]

There is no shared base today. The following are copied nearly verbatim across IEEEST, ST2CUT,
IEE2ST and PSS2A:

- the Vcutoff gate;
- the 4-root limit/cutoff `rootTest`/`rootTrigger`/`rootCheck`;
- `updateLimitFlags`/`outputLimitStatus`;
- Lsmax/Lsmin/Vcu/Vcl `set()` handling (0 → ±999);
- `selectedInput`/`supportedMode`.

A `StabilizerBlockDynamics<N>` on the unified template, with `Signal<N,4>` in place of the five
private `LinearValue` structs, would remove an estimated 30–40% [I]. It must support bypassed
stages and keep forward-Euler stepping. IEEEST and ST2CUT reject input mode 2, while IEE2ST and
PSS2A accept it; decide which behaviour is intended.

### 3.7 Loads, genmodels, other [R]

- The IEEL curve (a1–n6 table plus voltage/frequency factors) is copied verbatim between
  `ElectronicLoad` and `IEELLoad`. The term-merge loop is duplicated in `IEELParameters.h` and
  `LoadTemplateAdapters.cpp`. Fix: an `IEELCurve` helper.
- The WSCC characteristic is copied between `WSCCLoad` and `LoadTemplateAdapters`. The
  "extended" test uses exact `!= 0` in 6 places in WSCCLoad but a 1e-12 tolerance in the
  others.
- CIM5 and CIM6 have twin `set()`/`clone()` and saturation members. Slip bracket-and-bisect is
  written twice (WECCMotor3, MotorLoadDQ). WECCMotor3 has its own dense 6×6 solver. MVA rescaling
  is done 4 ways, and the load-factor parameter is `lfm`=0.85 in two models but
  `load_factor`=0.8 in MotorLoadDQ.
- GENTPJ writes its equations twice, once as doubles and once as `Dual`. Once `signal_math` gains
  the operations from 3.2, template `terms()` on the scalar type.
- Static-load boilerplate (input lookup, six P/Q getter overloads) is repeated in IEELLoad,
  WSCCLoad, ElectronicLoad and MotorDLoad. CompositeLoad has six identical sum loops.
- Genmodel saturation is already consistent: every genmodel uses `utilities::Saturation`.

---

## 4. Which models can move onto the templates without changing DAE behaviour

| Model(s)                                            | Template | Behaviour-preserving?                    | Notes                                                                                                                                  |
| --------------------------------------------------- | -------- | ---------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------- |
| WpidHy                                              | Governor | **Yes**, including explicit mode         | 8 fixed states, no roots, infinite bounds keep the template's limit logic inactive. Return the existing step limit. About 20% smaller. |
| MNLEX2                                              | Limiter  | **Yes**                                  | Output clamp and rate freeze already match `detail::clamp`/`limitedRate`. Removes the hand Jacobian.                                   |
| AC7B, AC8B, ESAC6A, ESST2A, IEEET3, SCRX            | Exciter  | DAE yes; explicit changes (Euler → Heun) | PI hold maps to `mVariableLimit` as in ST6B. AC7B/AC8B's Efd feedback loop can be removed. The implicit V_FE bound needs care.         |
| ESST1A, EXST1, EXAC4, ESAC5A                        | Exciter  | DAE yes; explicit changes                | One algebraic state with state-bound limits.                                                                                           |
| OEL4C                                               | Limiter  | Small change                             | Needs a time argument, or a latched `delayElapsed`.                                                                                    |
| TG2, Tgov1Variants, Hygov4, HygovDB, IeeeG2, GPWSCC | Governor | DAE yes; explicit changes (Euler → RK4)  | Removes 30–45% of the hand-derived Jacobians [I].                                                                                      |
| IeeeG3, REECA1 family, REPCA1, stabilizers          | Unified  | Needs an active-state mask               | Variable state count.                                                                                                                  |
| EXPIC1, ESST4B                                      | Exciter  | No: adds roots where there are none      | ESST4B also has a true algebraic loop (needs a closed-form solve like ST6B).                                                           |
| EXAC1, ESST3A (static branch)                       | Exciter  | No                                       | 2 algebraic states, algebraic-clamp root, IDA-specific rearm logic.                                                                    |
| IEEEtype1/2, DC1A/2A, IEEEX1, SEXS                  | —        | No                                       | Efd is a differential state, 4-input legacy layout, limiter flags exposed as local states.                                             |
| Tgov3, Gast2A                                       | —        | Low value                                | Time-dependent fast valving and custom roots. Only the DAE core would be shared.                                                       |

---

## 5. Where GridBlock sub-objects can be used reliably

Constraints of the block library [V/R]:

- Block limiters (`ValueLimiter`/`RampLimiter`) add algebraic states and roots, and release
  with `resetLevel` hysteresis (`Block.h:28-31,66-70`).
- `ANTI_WINDUP_LIMITS` is declared but not implemented, so blocks cannot reproduce
  non-windup state limits.
- Blocks are single-input, with an optional derivative input. Using them renames and moves
  states, which breaks fixed ModelDescription state indices and checkpoints.
- `IntegralBlock` uses trapezoidal stepping and `DeadbandBlock` is stateful with hysteresis, so
  neither matches the static forms the new models use.
- `DelayBlock` is a transport delay, not a protection timer.

Reasonable candidates:

- SEXS and the base first-order Exciter: output clamp plus lag. SEXS releases immediately,
  while blocks wait for the reset level; that small difference needs accepting or a block
  option.
- Unlimited first-order measurement filters (WT3E1/WT4E1 Vf/Pf, REGCA1 Vf, the MotorDLoad
  voltage/thermal lag). Even here, state names and partitioned-mode results change, so
  `LeadLagKernel(0, T)` is the better tool.

Avoid:

- any limited gate, valve or regulator;
- algebraic loops (IeeeG3 gate feedback, Gast2A/GGOV1 low-value selectors);
- source-multiplied or rectifier stages;
- the PSS2A ramp-tracking filter.

**Recommendation:** treat `LeadLagKernel`-style stateless kernels (section 3.3) as the "block
library" for composite models. Keep `GridBlock` for user-assembled control diagrams.

---

## 6. Inconsistent patterns to standardize

- **Exceptions:** consistent. Every model directory uses `InvalidParameterValue` [V]. However,
  some throw from inside residual evaluation (REECA1E, REECA1, REECC1), and LccDcLine never
  throws (it sets status `InvalidData` instead).
- **Copyright headers** [V]: the PR #332 files (ESAC8B, Wehgov, Wsieg1,
  GovernorBlockDynamics.h) and GenModelGENTPJ use a 2-line header. MotorLoadDQ and Shaft5 say
  "2026" instead of "2014-2026".
- **Factory registration** [V]:
  - `exciters/Exciter.cpp:74-129` mixes `static … // NOLINT` with non-static entries (lines 81,
    117-120), and `gfe…` with `gFe…` naming. The entries are already inside an anonymous
    namespace, so `static` is redundant there.
  - Governor factory names mix numbered (`gFgov3`) and named (`gFgovTgov3`) styles.
    `GovernorTypes.h` omits Gast2A and Tgov3.
  - Loads register in four places: `ZipLoad.cpp`, `MotorLoad.cpp`, per-model files, and per-model
    anonymous namespaces.
  - Renewables register in `generators/Generator.cpp`, and IEEEVC in `DynamicGenerator.cpp`.
  - REPCB and LccDcLine have no factory entry.
  - Aliases are done two ways: extra factory names (esdc1a, esst5b, …) or thin subclasses
    (ESST7B, ST7C, EXDC4, IEEX2A, IET5A).
- **`set()` flow** [R]:
  - Three patterns: `trySet` → lowercase → `trySetLocal`; `trySetLocal` only; `trySet` only.
  - Post-set side effects compare the raw `param`, so case variants skip them (REPCA1, OEL4C,
    `ExcitationLimiter` "threshold").
  - MotorLoadDQ re-implements `set`/`get` alongside its ModelDescription and has its own
    validators instead of `parameterValidators`.
  - Validation happens in `set()` (stabilizers and some exciters) or in `dynObjectInitializeA`
    (most others).
- **Member naming** [R]: m-prefix (newer template users, IeeeG3, WpidHy, MotorLoadDQ,
  TimeOverCurrentRelay), bare PSS/E names (most), `params.X` structs (Gast2A, LegacyVariants),
  `mp_` (Stabilizer base). In Shaft5, `mHP` means inertia M, which collides with the prefix
  convention.
- **Root margins** [R]: 1e-4, 1e-5, 2e-6, 1e-8 and 1e-9 all appear, with no rationale. Use one
  named constant per class of root.
- **Limit-state reporting** [R]: legacy `OUTSIDE_VOLTAGE_LIMITS`/`POWER_LIMITED` flags,
  per-model `OBJECT_FLAG5..10` enums, and private template direction arrays (see B14).
- **Units** [R]: WECCMotor3 time constants use `units::one`. MBASE is read as `units::MVAR` in
  places and as `MW` elsewhere. π is written as a literal, `kPI` or `std::numbers::pi`.
  `thetap` is declared in rad in some models and deg in others (B6).
- **Residual sign** [R]: IEEEVC writes alg − f with +1 on the diagonal; everything else writes
  f − alg with −1.
- **Jacobian diagonal** [V]: the governor template assigns `state[i]` and `-cj` as two triplets
  (relying on `MatrixData` summing duplicates). The exciter and limiter templates combine them
  into one. Harmless, but should be unified with 3.1.
- **Naming and namespaces** [R]: limiters use `griddyn::limiters` and an `ExcitationLimiterXXX`
  prefix with snake_case state names. Renewables use `griddyn` with bare names. Relays are split
  between `griddyn::relays` and `griddyn`. The same rotor-flux role has three naming schemes
  across GENROU, GENTPJ and GENSAL.
- **Docs** [R]: three doc styles in exciters (`@brief`, LaTeX with "@par Equation source", or
  one-liners). Some ModelDescription text is auto-generated filler ("D pmax", "Psse match").
  Leftover printf comments remain in IEEEtype1/IEEEtype2.

---

## 7. Suggested order

1. **Fix the bugs (section 2).** Add the generic "`timestep()` vs integrated `derivative()`"
   test across all registered models; it would have caught B2–B4. Move the B1 latches into
   root-driven logic or `updateA`.
2. **Extend `SignalMath.h`** (3.2) and add Signal-aware kernels (3.3). Purely additive, no
   behaviour change.
3. **Unify the template DAE core** (3.1) with the integrator and anti-windup kept per family.
   Results stay identical. Expose the limit direction as local state (B14).
4. **Mechanical migrations with identical results:** WpidHy, MNLEX2, the renewable FD-Jacobian
   helper, the IEEL/WSCC curve helpers, the stabilizer lead-lag/washout via kernels, and the
   rectifier-inversion helper.
5. **Migrations that change explicit-mode results** (exciter Signal-engine group, scalar
   governors, stabilizer base, renewables to analytic Jacobians). Do these with regression
   baselines.
6. **Style sweep** (section 6): headers, factory registration, `set()` flow, root-margin
   constants, naming. Best done as one PR per family so diffs stay reviewable.
