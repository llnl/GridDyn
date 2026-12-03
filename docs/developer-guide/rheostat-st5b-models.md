# IEEET4, IEEEX4, EXDC4, and ST5B exciters

December 2026 implementation adds native Type 4 rheostat dynamics and the
IEEE ST5B regulator. DYR and explicit compact DYD records accept IEEET4,
IEEEX4, EXDC4, ST5B, and ESST5B. ST5B and ESST5B use the same native class;
EXDC4 has a separate class with its documented speed-scaling default.

The corpus contains 30 IEEET4 and 35 IEEEX4 records in Base.dyr and a
parameter-free ESST5B DYD record. The portable Type 4 inventory fixture
preserves all 65 parameter sets while remapping their bus and machine IDs
to one reader target. It is a parameter/import audit, not a physical network.

## Sources and equation review

- [PowerWorld IEEET4 diagram and table](https://www.powerworld.com/WebHelp/Content/TransientModels_HTML/Exciter%20IEEET4.htm)
- [PowerWorld IEEEX4 diagram and table](https://www.powerworld.com/WebHelp/Content/TransientModels_HTML/Exciter%20IEEEX4.htm)
- [PowerWorld EXDC4 diagram and table](https://www.powerworld.com/WebHelp/Content/TransientModels_HTML/Exciter%20EXDC4.htm)
- NEPLAN Exciters manual, printed pages 104-105 (IEEET4), 114-115 (IEEEX4),
  and 143-144 (ST5B). Its saturation description specifies a cutoff quadratic
  feedback voltage calibrated at E1*SE1 and E2*SE2.
- [OpenIPSL ST5B](https://github.com/OpenIPSL/OpenIPSL/blob/9a595ebfe42696650108dbaa47b112cf7afb24e1/OpenIPSL/Electrical/Controls/PSSE/ES/ST5B.mo),
  pinned at commit 9a595ebfe42696650108dbaa47b112cf7afb24e1.
- [OpenIPSL limited lead-lag](https://github.com/OpenIPSL/OpenIPSL/blob/9a595ebfe42696650108dbaa47b112cf7afb24e1/OpenIPSL/NonElectrical/Continuous/LeadLagLim.mo)
  and [variable-limit lag](https://github.com/OpenIPSL/OpenIPSL/blob/9a595ebfe42696650108dbaa47b112cf7afb24e1/OpenIPSL/NonElectrical/Continuous/SimpleLagLimVar.mo).

The C++ equations were implemented for GridDyn. At the pinned OpenIPSL
revision, ST5B's UEL/OEL filter outputs do not feed a selector, and their
second stages repeat the first-stage time constants. GridDyn follows the
NEPLAN diagram's three-path selector and the distinct second-stage
parameters. The field bounds use actual terminal VT, while the voltage
transducer accepts the generator's compensated sensing signal. These choices
are deliberate differences from that OpenIPSL source.

The pinned OpenIPSL SimpleLagLimVar also continues integrating its internal
state while its output is clipped, then reinitializes on an inward drive.
GridDyn instead uses its shared non-windup state retention and release
behavior described below. In particular, relaxation of a moving field
ceiling can expose different internal states in the two implementations.
Matching the unsaturated transfer function does not establish equivalence
of those limited trajectories.

## Type 4 rheostat and field loop

Let error be the reference plus stabilizer and host limiter actions minus
sensed voltage. IEEEX4 filters sensed voltage with TR; IEEET4 and EXDC4 use
the direct input. With nonzero KR, IEEET4/EXDC4 implement:

```text
dVRH/dt =  1/TRH     if error >= KR
        = -1/TRH     if error <= -KR
        =  0        otherwise
```

KR=0 selects continuous travel error/TRH. IEEEX4 instead uses:

```text
dVRH/dt = (VRMAX - VRMIN)/(KV*TRH) * clamp(error, -KV, KV)
```

VRH is an anti-windup integrator bounded by VRMIN/VRMAX. Fast contacts
select VRMAX when error >= KV and VRMIN when error <= -KV; otherwise
the field loop uses VRH:

```text
TE*dUF/dt = selectedVR - effectiveKE*UF - saturationVoltage(UF)
EFD = UF * omega       when SPDMLT=1
    = UF               otherwise
```

Saturation is the cutoff quadratic feedback voltage, with factors SE1/SE2
calibrating E1*SE1 and E2*SE2. SE2=0 disables saturation. An enabled fit
requires ordered voltage points and increasing feedback values.
TE, TRH and KV must be positive; TR and KR may be zero. IEEET4 and IEEEX4
default SPDMLT to zero. EXDC4 defaults it to one, following its diagram.

Initialization implements the documented automatic values without replacing
the imported parameters:

```text
if VRMAX == 0:
    effectiveVRMAX = saturationVoltage(E2) + max(KE, 0)*E2
    effectiveVRMIN = -effectiveVRMAX
if KE == 0:
    effectiveKE = (effectiveVRMAX/10 - saturationVoltage(UF))/UF
```

Automatic KE requires a positive initial UF. The effective values are
available as ke_effective, vrmax_effective, and vrmin_effective. Initialization
seeds VRH from the field feedback and sets the reference bias for zero error.
Upper-limit adjustment follows GridDyn's normal/strict exciter policy.

## ST5B regulator

The filtered voltage error passes through high-value UEL and low-value OEL
gates before the stabilizer signal is added. Three independent paths process
that common drive, each with two bounded lead-lag stages:

```text
error = reference - filteredSensedVoltage
drive = min(max(error, UELthreshold), OELthreshold) + VS
mainPath: (1+s*TC1)/(1+s*TB1), then (1+s*TC2)/(1+s*TB2)
UELpath:  (1+s*TUC1)/(1+s*TUB1), then (1+s*TUC2)/(1+s*TUB2)
OELpath:  (1+s*TOC1)/(1+s*TOB1), then (1+s*TOC2)/(1+s*TOB2)
selected = OELpath      if OELthreshold < error
         = UELpath      if UELthreshold > error
         = mainPath     otherwise
VR = clamp(KR*selected, VRMIN, VRMAX)
T1*dEFD/dt = VR - KC*XadIfd - EFD
field bounds = [VT*VRMIN, VT*VRMAX]
```

Each lead-lag output is bounded by VRMIN/KR and VRMAX/KR. Positive lead
times use the limited-feedback realization from IEEE Annex E:

```text
y = clamp((lead/lag)*u + (1-lead/lag)*x, VRMIN/KR, VRMAX/KR)
dx/dt = (y-x)/lead
```

A zero lead with positive lag uses a bounded simple lag. Both times zero
bypass a stage; positive lead with zero lag is rejected. TR=0 and T1=0
bypass their blocks. KR must be positive. Field-current and machine dq
voltage signals are required. Actual VT is hypot(Vd,Vq), so compensation
changes sensing without changing the physical field ceiling.

By default, GridDyn converts its nonnegative limiter actions to error
thresholds. A positive VUEL sets the lower threshold to error+VUEL;
a positive VOEL sets the upper threshold to error-VOEL. A zero or negative
action leaves that gate inactive, allowing the other limiter to take over.
OEL has selection priority when both limiters act. Set
absolute_limiter_inputs=1 for literal NEPLAN/OpenIPSL error thresholds;
sources must then supply compatible inactive values and initial thresholds.

Initialization sets VR=EFD+KC*XadIfd, seeds all regulator filter states at
VR/KR, and derives the reference bias. Incompatible initial limiter inputs
or field limits are rejected.

## Readers and defaults

The strict positional schemas are:

```text
IEEET4 / EXDC4 (11): KR TRH KV VRMAX VRMIN TE KE E1 SE1 E2 SE2
IEEEX4        (11): TR TRH KV VRMAX VRMIN TE KE E1 SE1 E2 SE2
ST5B / ESST5B (18): TR TC1 TB1 TC2 TB2 KR VRMAX VRMIN T1 KC
                   TUC1 TUB1 TUC2 TUB2 TOC1 TOB1 TOC2 TOB2
```

Type 4 accepts an optional appended SPDMLT, validated as 0 or 1. DYR uses
BUS 'MODEL' ID parameters /. Compact DYD uses
MODEL BUS "BUS NAME" BASE_KV "ID" : parameters /. Model names are case
insensitive. Count, complete finite numeric consumption, model parameter
validation and generator binding precede replacement of an existing exciter.
Type 4 validation rejects equal regulator limits and automatic ceilings that
produce an empty range during the import check, before replacing a controller.

The observed parameter-free ST5B/ESST5B DYD `#9 def` form uses the
user-selected OpenIPSL compatibility defaults:

```text
.025 .1 .2 1 1 1 10 -10 .58 .3 1 1 1 1 1 1 1 1
```

Every such import warns that it uses OpenIPSL ST5B defaults and that
PSLF-version trajectory parity is unverified. This is an explicit
compatibility choice; it does not establish the default table of PSLF 16.1.
General vendor selector, named-parameter and trailer layouts remain outside
these strict schemas.

## Solver integration and validation

Both implementations use ExciterBlockDynamics for residuals, differential
rates, algebraic field output, analytic Jacobians and explicit stepping.
Fixed state slots remain present with zero rates when a block bypasses.
Type 4 adds roots for fast contacts and rheostat deadband transitions;
ST5B adds roots for UEL/OEL path selection. Transitions notify the host
that the Jacobian branch changed.
ST5B holds the selected path, and its host-action gates, fixed between root
events. Small solver probes around an inactive zero limiter action therefore
use the same equations and derivatives. Root checks and explicit stepping
update the active branch from the actual limiter signals.

The ST5B field lag retains its internal state while a moving ceiling
tightens against an outward drive. Output follows the tighter bound.
An inward drive resets the retained state to that bound before release;
relaxing the bound past the retained state also releases integration.
Root callbacks and explicit stepping share that behavior.

All models accept routed UEL/OEL inputs. They have no washout and export
the excitation-stabilizing signal VF=0. They do not provide ST7C VFB.

Dedicated tests cover initialized residuals, factories and cloning,
hand-calculated rheostat/field rates, automatic KE/VRMAX, independent
ST5B paths, Type 4 speed-scaling defaults and overrides, limiter
takeover/release, moving field bounds, bypasses and
finite-difference Jacobians. Reader fixtures attach every spelling to
IEEE14 GENROU machines, test DAE and paired equation Jacobians, process
reference events, and run BasicODE and enabled CVODE partitioned solvers.
Malformed records verify preservation of existing controllers. The ESST5B
default fixture checks the compatibility values and initializes a network.

Review regressions compare Type 4 rheostat ramp and fast-contact trajectories
with closed-form field-loop solutions. ST5B's unsaturated response is compared
with the independent partial-fraction step response of its published two
lead-lags and firing-control lag. Coupled pickup/release tests connect actual
GridDyn limiter objects to all five factory spellings.

Generic inverter/classical factory sweeps exclude these models, following
the existing advanced-exciter pattern. Dedicated synchronous-machine cases
provide their signal and solver coverage.

Local Windows Debug validation on 2026-12-02 passed:

- GeneratorComponentTests: 468 passed, including 33 dedicated native tests.
- FileReaderTests: 121 passed and 2 skipped, including 11 dedicated reader tests.
- NetworkComponentTests: 94 passed.
- ModelComparisonTests: 113 passed.
- cpplint and clang-tidy passed for the changed C++ files and new model headers.
  Clang checks also enabled errors for signed comparisons and incomplete
  aggregate/designated initializers.
- Markdown rule checks and git diff --check passed.

GitHub CI has not been run for this working-tree change.

Independent PSS/E, PSLF and Modelica trajectory validation remains open.
Local equation, derivative and network-step tests do not establish vendor
trajectory parity or WECC certification.
