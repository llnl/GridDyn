# ST6B, ESST6B, ST7B, ESST7B, and ST7C

These native static exciters cover the ESST6B and ESST7B records in
`griddyn_test_cases/pslf/test21exc-V161.dyd` and add the ST7C reference-feedback
export required by nonzero UEL2C KFB. The corpus records contain only `def`;
they do not publish their PSLF 16.1 parameter values.

## References and source differences

Equations were written for GridDyn from the published diagrams and checked
against available source implementations, retrieved December 8, 2026:

- [PowerWorld ST7C diagram and parameters](https://www.powerworld.com/WebHelp/Content/TransientModels_HTML/Exciter%20ST7C.htm).
- NEPLAN Exciters manual, printed pages 145-148: ST6B, its CIM variant,
  and ST7B. The modified ST6B diagram also shows PID derivative action,
  firing delay, and voltage-source selection.
- [Dynawo BaseSt6](https://github.com/dynawo/dynawo/blob/master/dynawo/sources/Models/Modelica/Dynawo/Electrical/Controls/Machines/VoltageRegulators/Standard/BaseClasses/BaseSt6.mo)
  and [BaseSt7](https://github.com/dynawo/dynawo/blob/master/dynawo/sources/Models/Modelica/Dynawo/Electrical/Controls/Machines/VoltageRegulators/Standard/BaseClasses/BaseSt7.mo).
- [InterPSS ST6B schema tests](https://github.com/InterPSS-Project/ipss-plugin/blob/master/ipss.test.plugin.core/src/test/java/org/interpss/core/adapter/builder/dstab/St6bExciterTest.java),
  [ST7B tests](https://github.com/InterPSS-Project/ipss-plugin/blob/master/ipss.test.plugin.core/src/test/java/org/interpss/core/adapter/builder/dstab/St7bExciterTest.java),
  and [ST7C tests](https://github.com/InterPSS-Project/ipss-plugin/blob/master/ipss.test.plugin.core/src/test/java/org/interpss/core/adapter/builder/dstab/St7cExciterTest.java).

The checked OpenIPSL checkout does not contain these models. InterPSS
publishes the single-machine infinite-bus reference cases described below.
Independent PSLF trajectories for the ESST variants remain unverified.

There are material source differences. The PowerWorld ST7C and NEPLAN ST7B
diagrams show positive field feedback at the final summing point. Dynawo
BaseSt7 subtracts it, and the current InterPSS equation tests follow that
negative polarity. GridDyn follows the published positive sign. At KIA=1,
the unfettered ST7B loop produces integral action; an independent analytic
step test verifies this property. Tests against those negative-feedback
implementations would not establish parity with this equation choice.

ST6B takes its KG feedback after the terminal-voltage multiplier. The
published ST6B fault checkpoints distinguish the two possible taps. At
0.05 s VT drops to 0.78224 pu, and VG drops from 0.221175 to 0.221096 pu
in the first 0.5 ms. This slope agrees with KG times the source-scaled field.
For ESST6B with nonzero TS, GridDyn uses the tap before the firing lag shown
in the modified NEPLAN diagram. The general Dynawo rectifier circuit and
NEPLAN's additional selectors and source reactance are outside this profile.

## ST6B and ESST6B

The sensed voltage passes through TR, with TR=0 bypass. The voltage error
passes through a UEL high-value gate. OEL=1 subtracts the host OEL action
before that gate; OEL=2 subtracts it after the gate. The stabilizer action
then enters the PID input.

```text
PID = clamp(KPA*error + integral + KDA*(error-xD)/TDA, VAMIN, VAMAX)
dIntegral/dt = KIA*error, with non-windup limits on the combined PID output
TDA*dxD/dt = error-xD
inner = clamp((KFF+KM)*PID - KM*VG, VRMIN, VRMAX)
currentCeiling = max(VRMIN, KLR*(KCL*ILR-XadIfd))
VR = min(inner, currentCeiling)
source = abs(actualTerminalVoltage) if VRMULT=1, otherwise 1
TG*dVG/dt = KG*source*VR-VG
TS*dEfd/dt = source*VR-Efd
```

KDA=0 disables the derivative path; nonzero KDA requires positive TDA.
KIA=0 uses a proportional/derivative regulator without an integral state.
TG=0 solves the algebraic inner feedback loop with denominator `1+KM*KG*source`
before applying its limits. TS=0 bypasses the firing lag. The current ceiling
is literal, including KLR=0; it is not silently disabled.

The `kci` XML parameter is an alias for `kcl`. ST6B and ESST6B share native
behavior but have distinct positional schemas. PSS/E ST6B uses VRMULT=1,
TS=0; ESST6B supplies those two parameters explicitly.

## ST7B, ESST7B, and ST7C

The reference passes through the selected UEL/OEL summation or takeover
locations and the VMIN/VMAX limit. This limited reference is VFB. VS and the
sensed-voltage lead-lag enter after VFB.

```text
VC = TR-filtered sensed voltage, with TR=0 bypass
VM = (1+s*TG)/(1+s*TF) * VC
VFB = clamp(reference after selected limiter inputs, VMIN, VMAX)
VA = KPA*(VFB + VS - VM)
F = KIA/(1+s*TIA) * Efd
VA = min(max(VA, VT*VRMIN-KH*F), VT*VRMAX-KL*F)
drive = (1+s*TC)/(1+s*TB) * VA + F
drive = selected output UEL/OEL takeover(drive)
ST7B: Efd = clamp(drive, VT*VRMIN, VT*VRMAX)
ST7C / ESST7B: TA*dEfd/dt = drive-Efd, with those non-windup state limits
```

VT is the actual machine dq-voltage magnitude, independently of compensated
sensed voltage. The two internal feedback gates execute in their diagram
order even when their thresholds overlap. ST7C and ESST7B allow TA=0 bypass.
PSS/E ST7B has no firing lag and rejects nonzero TA.

At both reference and output takeover locations, the NEPLAN ST7B diagram
applies OEL first and UEL last. The PowerWorld ST7C diagram applies UEL
first and OEL last. The distinction matters for conflicting absolute limits.
ESST7B uses the ST7B order pending independent verification of the PSLF variant.

KIA and TIA must be positive. A zero denominator TF or TB requires its
numerator TG or TC to be zero, respectively, and then bypasses that lead-lag.
Implicit algebraic positive-feedback variants with TIA=0 are not inferred.

UEL/OEL selectors 0, 1, 2, and 3 mean disabled, reference summation,
reference takeover, and output takeover. ST6B OEL supports only 0, 1, and 2.
Disabled selectors reject an attached host route requiring that input.

By default, takeover gates translate positive GridDyn actions into a raised
or lowered gate level relative to the incoming signal. Root-selected branches
keep neutral limiter probes from changing the Jacobian during Newton
iterations. Only translated takeover gates generate pickup and release events.
`absolute_limiter_inputs=1` accepts absolute takeover
levels. Summation inputs retain the host sign convention: +UEL and -OEL.

## ST7C feedback export and host routing

Only ST7C exports VFB as `ExciterFeedbackSignal::UEL_FEEDBACK`. It is the
limited reference, not Efd, the inner field feedback F, or the voltage error.
It includes reference-limiter derivatives, and its derivatives vanish when
the reference limiter clips. The other models do not advertise this signal.
All models export zero excitation-stabilizing VF; their inner regulator
feedbacks are not substituted for that signal. None exports exciter VFE.

The generator collects current UEL/OEL algebraic outputs before evaluating
VFB, then refreshes limiter inputs. This makes limiter residuals agree with
the feedback chain-rule Jacobian. Explicit generator stepping also seeds
feedback from the accepted limiter outputs before advancing their states.
An attached voltage compensator initializes before the limiter's feedback
filter so both use the same initial sensed voltage.
UEL2C with filtered and unfiltered nonzero KFB is covered in a coupled GENROU
network, including positive UEL pickup.

## Positional schemas and default records

DYR and explicit GridDyn compact DYD records use these strict layouts:

```text
ST6B (17): OEL TR KPA KIA KDA TDA VAMAX VAMIN KFF KM KCL KLR ILR VRMAX VRMIN KG TG
ESST6B (17): TR KPA KIA VAMAX VAMIN KFF KM KG TG VRMAX VRMIN KCL KLR ILR OEL VRMULT TS
ST7B (16): OEL UEL TR TG TF VMAX VMIN KPA VRMAX VRMIN KH KL TC TB KIA TIA
ESST7B (17): TR KPA KIA TIA TB TC TF TG KL KH VRMAX VRMIN VMAX VMIN OEL UEL TA
ST7C (17): OEL UEL TR TG TF VMAX VMIN KPA VRMAX VRMIN KH KL TC TB KIA TIA TA
```

The vendor-name ESST7B layout includes TA and is not a PSS/E ST7B alias.
Its explicit positional mapping follows the available vendor-name fixture
layout; a version-specific PSLF manual/schema check remains pending.
Extra fields, invalid selectors, nonnumeric values, impossible bypasses,
and invalid bounds are rejected before replacing an existing controller.
General named PSLF payloads, extra vendor selectors, and trailers are not
inferred.

For the two corpus `def` records, the reader emits a warning and expands
documented [Dynawo ST6B sample parameters](https://github.com/dynawo/dynawo/blob/master/nrt/data/SMIB/IEEE/PmConstSt6bPss3b/SMIB.par)
or [ST7B sample parameters](https://github.com/dynawo/dynawo/blob/master/nrt/data/SMIB/IEEE/PmConstSt7bPss2a/SMIB.par).
ST6B uses zero KDA and TS; ESST7B adds GridDyn's explicit TA=0.02 choice.
These are reproducible compatibility profiles, not verified PSLF 16.1
defaults. The warning names that distinction. No default record is inferred
for ST7C.

## Initialization and validation

Initialization solves the inner feedback loops at the requested initial
field voltage and seeds every retained filter. ST7 initializes
`F=KIA*Efd` and `VA=(1-KIA)*Efd`, adjusted for active output takeover.
Unavailable machine inputs, zero initial source voltage, incompatible
current limits, and unrealizable equilibria fail explicitly. The common
initial-limit policy can expand exceeded upper limits with a warning;
strict initialization rejects them.

Explicit substeps include feedback gains as well as time constants. Tests
verify every imported field in all five layouts, factory cloning,
initialization residuals, finite-difference Jacobians, positive-feedback
analytic responses, PID derivative action, algebraic bypasses, current
limits, source multipliers, gate positions, root rearming, and moving field
limit release. Network fixtures exercise DAE and partitioned basicode/CVODE
integration and reference events.

GridDyn's two-bus fixture uses the published GENROU parameters, a
constant-impedance load and a single 0.1 pu tie equivalent to the reference
network's parallel circuits. CI uses three rounded checkpoints per model.
[Reference network and parameters](https://github.com/InterPSS-Project/ipss-plugin/tree/74d795ab39f6590fafcfd3b1a5f91647a8ee7253/ipss.test.plugin.core/testData/adapter/psse/v33/SMIB).

- For ST6B, a three-cycle fault with reactance 0.2 pu exercises the
  terminal-voltage multiplier. The review compared Efd, sensed voltage and
  VG at 72 samples before, during and after the fault. The upstream envelopes
  are 0.00844, 0.00025 and 0.0000783 pu, respectively. Samples at the
  switching instants and within one reference integration step are omitted.
  [ST6B reference values, Case71](https://github.com/InterPSS-Project/ipss-plugin/blob/74d795ab39f6590fafcfd3b1a5f91647a8ee7253/ipss.test.plugin.core/src/test/java/org/interpss/core/dstab/reference/EmbeddedTrajectoryValues.java).
- For ST7B and ST7C, a 0.001 pu reference pulse from 0.05 to 0.10 s
  exercises positive field feedback and the ST7C firing lag. The review
  compared Efd and the first-order field feedback with 40 PSS/E 36.7
  checkpoints per model through 1 s, using the upstream per-model error
  envelopes. [PSS/E reference values, cases 41 and 42](https://github.com/InterPSS-Project/ipss-plugin/blob/74d795ab39f6590fafcfd3b1a5f91647a8ee7253/ipss.test.plugin.core/src/test/java/org/interpss/core/dstab/reference/EmbeddedNativeTrajectoryValues.java).
