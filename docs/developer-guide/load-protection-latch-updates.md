# Load protection latch updates: sampled, accepted-step and root-driven designs

Status: design note for possible future work, December 2026. The periodic
(sampled) mode described in [Current implementation](#current-implementation)
is what GridDyn implements now. The other modes are proposals.

How simulation tools should update hysteresis and minimum-hold latches in
aggregate load models is still an open research question. The reference
implementations of the CMPLDW components (PSLF, PSS/E) evaluate these latches
once per fixed integration step. Measured-response studies have not shown that
one update strategy matches field behavior better than another. GridDyn
therefore follows the periodic basis of the source models for now, and keeps
the design open so other modes can be added and compared.

## Latch taxonomy

The latches in the current load models fall into three kinds. Each kind has
different requirements.

| Kind                                         | Examples                                                                                         | Monotone state | Exact event exists?                                                                                            |
| -------------------------------------------- | ------------------------------------------------------------------------------------------------ | -------------- | -------------------------------------------------------------------------------------------------------------- |
| Running min/max hold of an algebraic voltage | ElectronicLoad minimum voltage (Vd1/Vd2/Frcel); MotorDLoad contactor (Vc1off/Vc2off/Vc1on/Vc2on) | held value     | No. Terminal voltage is algebraic, so there is no dV/dt to root on, and a minimum is not a threshold crossing. |
| Time integral of a voltage-dependent rate    | MotorDLoad inverse-time stall (accumulate f/cycles(V) until it reaches 1)                        | accumulator    | Yes, if the accumulator is a differential state (root at A = 1).                                               |
| Threshold plus definite timer                | MotorDLoad Vstall/Tstall, Vrst/Trst, Vtr1/Ttr1 and Vtr2/Ttr2                                     | timer flags    | Yes. These use roots already.                                                                                  |

The third kind is already root-driven. This note covers the first two.

## Continuity requirement for any sampled update

A periodic update runs through the `EventTypeAdapter<CoreObject>` path
(`updateA`/`updateB`). That adapter always returns `ChangeCode::NO_CHANGE`, so
the dynamic loop does not reinitialize the DAE afterwards. Any latch value that
`updateA` changes must therefore leave the residual unchanged at the current
point. Otherwise IDA continues from an inconsistent state.

- **Minimum hold (ElectronicLoad).** `tripFactor` takes the
  `V <= Vmin` branch when the hold is lowered to V, and that branch does not
  depend on Vmin. The update is continuous as written.
- **Contactor (MotorDLoad).** The original direction-based min/max update
  multiplied power by a held fraction, so a sampled change caused a jump.
  The contactor is now written as a **play operator**:

  ```text
  effective(V) = clamp(held, onCurve(V), offCurve(V))
  ```

  - `offCurve` ramps from 0 at Vc2off to 1 at Vc1off.
  - `onCurve` ramps from 0 at Vc2on to 1 at Vc1on.
  - The residual and Jacobian use `effective(V)`, a continuous piecewise-linear
    function of the measured voltage.
  - `updateA` stores `held = effective(V)`, which gives the same value at the
    update point.
  - When Vc1on >= Vc1off and Vc2on >= Vc2off, the on-curve lies at or below the
    off-curve. In that case the operator equals the original rising/falling
    logic at every sample, and between samples it follows the curves
    continuously.
  - For other parameter sets the clamp bounds are ordered with min/max. That
    case is not defined by the reference model.

- **Stall flip (MotorDLoad).** Switching to locked-rotor admittance is a real
  discontinuity and needs a solver reset. The sampled update cannot report
  one, so it sets `inverseStallPending`. A dedicated root (index 8) changes
  sign when the flag is set. IDA locates that root right after the update, and
  `rootTrigger` applies the stall through the normal root/reset path.

## Current implementation

- `GridLoad::useDefaultLatchUpdatePeriod()` sets a half-cycle update period
  (pi / systemBaseFrequency) unless the user set `period`, `updateperiod` or
  `updaterate`. `GridComponent::dynInitializeB` then arms the updates.
- ElectronicLoad arms updates when Frcel < 1. With Frcel = 1 the hold has no
  effect.
- MotorDLoad arms updates when contactor protection is configured or Tstall < 0
  (inverse-time stall).
- The explicit `timestep()` path (power-flow time stepping) updates the same
  latches directly and applies a completed stall immediately.
- To turn sampling off for a load, set `period` longer than the run, for
  example 1e6 s. The latches then keep their initial values during the
  dynamic run. Setting `updaterate` to 0 does not turn it off: the resulting
  period saturates to `maxTime`, which reads as "unset", so the default
  half-cycle period is applied again. A per-load mode option (see below)
  would make this explicit.

### Where periodic sampling breaks down

- **Sub-period excursions are missed.** A voltage minimum shorter than the
  period is not recorded. With a half-cycle period this is consistent with
  reference tools that run at a half-cycle step, but results change with the
  period.
- **The inverse-time integral is first order in the sample period.** The
  trapezoid accumulation uses sampled voltages, so the stall time is quantized
  to the period, plus one root-location step.
- **Event load.** Every load with latches adds solver stop points at the
  sample period. On large systems with many composite loads, this caps the IDA
  step size during otherwise quiet periods. Loads currently share sample times
  only because they share a period and start time.
- **Systems without differential states run on power-flow time stepping.**
  In that case the explicit `timestep()` path and the update events both read
  the bus voltage. Right after a source step, that voltage can be a stale
  pre-solve value, and each `run(t)` call reinitializes the latches. This is
  existing power-flow stepping behavior and is not specific to sampling.

## Alternative modes for future work

### Accepted-step sampling

Update the latches after every accepted IDA step instead of at a fixed period.
The `SINGLE_STEP_MODE` mechanism already does this for FMI objects: they alert
`SINGLE_STEP_REQUIRED`, are added to `singleStepObjects`, and receive
`setState()` after each accepted step.

- **Pros:** no artificial stop points; resolution follows solver accuracy;
  latches stay consistent with the trajectory the solver accepted.
- **Cons:** results depend on solver tolerances and step history, so they are
  harder to compare with fixed-step reference tools. It still needs the play
  operator and the pending-root pattern for the stall flip. Single-step mode
  may change solver behavior for the whole system.

### Root-driven updates

- **Inverse-time stall:** add the accumulator A as a differential state with
  dA/dt = f0 / cycles(V_measured) while V < 0.565, and reset to 0 above it. Put
  roots at A = 1 (stall) and V = 0.565 (reset). This gives an exact stall time
  and removes the need for sampling for this latch.
- **Min/max holds:** these cannot be root-driven in general. Terminal voltage
  is algebraic, and a running minimum has no crossing to locate. A partial
  workaround is to root on the _filtered_ voltage derivative where a
  measurement lag exists: with Tv > 0, d(Vm)/dt = 0 marks a local extremum.
  The unfiltered case (Tv = 0) still needs sampling.

### Supporting more than one mode

A practical layout:

1. Add a per-load option, for example `latchupdate = periodic | step | root`,
   with `periodic` as the default.
2. Keep each latch's math in one function that takes (time, voltage) and
   returns whether a discontinuous flag changed. All modes call this function.
   Today that function is `updateContactor` / `updateInverseTimeStall` /
   `updateMinimumVoltage`.
3. Require the continuous form (play operator) for every hold, whatever the
   mode, so that only true discontinuities go through the reset path.
4. Route every discontinuous flip through a root, as the pending-stall root
   does now, so that no mode depends on the update adapter reporting a change.
   Another option is to extend `EventTypeAdapter<CoreObject>` so an object can
   report a `ChangeCode` from `updateA`. That is a core API change and would
   also benefit other periodically updated models.

### Validation needed before choosing a default

- Compare periodic (quarter-, half- and one-cycle periods), accepted-step and
  root-driven modes on the WECC composite-load benchmark faults (FIDVR cases)
  against PSLF/PSS/E outputs at their native step sizes.
- Measure the event-load cost of periodic sampling on large cases with many
  CMPLDW loads, for example ACTIVSg25k.
- Check sensitivity of stall timing and post-fault recovery to the sample
  period. If results are period-sensitive at a half cycle, the reference
  models themselves are step-size dependent, and this should be documented as
  a model limitation rather than tuned away.
