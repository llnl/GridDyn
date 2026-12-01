# IEEEX2, IEEX2A, EXAC3, ESAC3A, and EXST3

These native exciters add coverage for 148 DYR records in
griddyn_test_cases/Base.dyr: 34 IEEEX2, 4 IEEX2A, 59 EXAC3, 5 ESAC3A, and
46 EXST3. Related variants share implementation blocks while retaining their
different feedback signals, gate positions, and limits.

## References

Type 2 equations were checked against Dynawo commit
ea9aedcf804a147acc90c322c7404d65738f12a9:

- [IEEEX2](https://github.com/dynawo/dynawo/blob/ea9aedcf804a147acc90c322c7404d65738f12a9/dynawo/sources/Models/Modelica/Dynawo/Electrical/Controls/Machines/VoltageRegulators/Standard/IEEEX2.mo)
- [IEEX2A](https://github.com/dynawo/dynawo/blob/ea9aedcf804a147acc90c322c7404d65738f12a9/dynawo/sources/Models/Modelica/Dynawo/Electrical/Controls/Machines/VoltageRegulators/Standard/IEEX2A.mo)
- [Shared Type 2 blocks](https://github.com/dynawo/dynawo/blob/ea9aedcf804a147acc90c322c7404d65738f12a9/dynawo/sources/Models/Modelica/Dynawo/Electrical/Controls/Machines/VoltageRegulators/Standard/BaseClasses/BaseIEEEX.mo)

Published diagrams and parameter tables provide the other models and
independently show the Type 2 feedback connections:

- [PowerWorld IEEEX2](https://www.powerworld.com/WebHelp/Content/TransientModels_HTML/Exciter%20IEEEX2.htm)
- [PowerWorld IEEX2A](https://www.powerworld.com/WebHelp/Content/TransientModels_HTML/Exciter%20IEEX2A.htm)
- [PowerWorld EXAC3](https://www.powerworld.com/WebHelp/Content/TransientModels_HTML/Exciter%20EXAC3.htm)
- [PowerWorld ESAC3A](https://www.powerworld.com/WebHelp/Content/TransientModels_HTML/Exciter%20ESAC3A.htm)
- [PowerWorld EXST3](https://www.powerworld.com/WebHelp/Content/TransientModels_HTML/Exciter%20EXST3.htm)

Variable-bound integrator retention and release were checked against
OpenIPSL commit 9a595ebfe42696650108dbaa47b112cf7afb24e1:

- [IntegratorLimVar](https://github.com/OpenIPSL/OpenIPSL/blob/9a595ebfe42696650108dbaa47b112cf7afb24e1/OpenIPSL/NonElectrical/Continuous/IntegratorLimVar.mo)

The C++ implementation was written for GridDyn from these equations. Dynawo
Modelica code was not incorporated into the library.

## Type 2 and Type 2A

Both models filter terminal voltage, apply the optional TB/TC lead-lag,
and drive a limited KA/TA regulator followed by the TE field integrator:

    fieldFeedback = EFD * (KE + A * exp(B * abs(EFD)))
    TE * dEFD/dt = VR - fieldFeedback

Positive SE1/SE2 values calibrate the exponential saturation factor at E1/E2.
SE2=0 disables saturation. An enabled exponential fit requires two positive
factors and ordered, distinct voltage points; SE1=0 with SE2>0 is rejected.

IEEEX2 damping is s*KF/((1+s*TF1)*(1+s*TF2)), driven by **VR**.
IEEX2A damping is s*KF/(1+s*TF1), driven by **fieldFeedback**. IEEX2A's
field integrator has a zero lower bound; IEEEX2 permits negative EFD.

TR=0 and TB=TC=0 bypass their filters. TA=0 uses the direct regulator
equation. For IEEEX2 with TF2=0, that equation analytically eliminates its
direct regulator/washout loop. TF1 may be zero only when KF=0.
IEEX2A has no TF2 block and rejects a nonzero TF2 configuration.
VRMAX is a literal upper limit, including zero. Initialization rejects
nonfinite calculated saturation feedback before adjusting regulator limits.

UEL and OEL actions enter the voltage-error summing point. GridDyn adds VUEL
and subtracts VOEL, following the host's OEL-route convention.

## AC3 and AC3A

Both models implement the self-excited AC field loop and shared IEEE
rectifier-loading function:

    VFE = KE*VE + saturationFeedback(VE) + KD*XadIfd
    IN = KC*XadIfd/VE
    EFD = VE*FEX(IN) * optionalSpeed
    VR = VA*KR*EFD
    TE*dVE/dt = VR - VFE

The saturation factors calibrate a cutoff quadratic **feedback voltage**
at E1*SE1 and E2*SE2. The fit orders the voltage/feedback pairs internally
and preserves the original parameter values. This supports the two reversed
voltage-point records in the corpus. SE2=0 disables saturation.

Nonlinear damping uses the actual EFD output:

    h(EFD) = KF*EFD                         when EFD <= EFDN
           = KF*EFDN + KN*(EFD-EFDN)         otherwise
    VF = s*h(EFD)/(1+s*TF)

The minimum-excitation controls differ:

- EXAC3 subtracts VF before the input lead-lag, then selects
  max(leadLagOutput, KLV*(VLV-EFD)). Its field integrator has a zero floor
  and a direct ceiling named VFEMAX in the published legacy diagram. PSS/E
  records omit that ceiling. GridDyn defaults the omitted ceiling to 9999;
  its explicit extension can supply a different value.
- ESAC3A selects max(leadLagOutput, VUEL) and subtracts VF **after** that
  gate. VFEMIN bounds VE directly. VFEMAX bounds VFE; the implementation solves
  the current-dependent VE ceiling and supplies its analytic derivative
  with respect to XadIfd.

The AC3A gate is a takeover input. EXAC3's external UEL and both models' OEL
inputs enter their published summing points. Generator routing supplies
the named limiter ports; the action points remain model-specific.

TR=0, TB=TC=0, and TA=0 bypass their blocks. TF=0 is accepted when KF=KN=0;
otherwise the damping time constant must be positive. ESAC3A requires
positive KE for its current-dependent ceiling. If that ceiling falls below
VFEMIN during a transient, the field-integrator floor takes precedence.
VFEMIN and VFEMAX constrain VE and VFE respectively, so their numerical
values are validated independently. Initialization requires a nonempty
field-integrator range and rejects field-current feedback above VFEMAX.

Optional rotor-speed scaling is implemented. Standard EXAC3 DYR records
use Spdmlt=0. Speed-dependent variants require an explicit native parameter
or the documented extended positional input below.

## ST3

EXST3 has a separate single-regulator implementation. It uses the existing
compound-source rectifier helper to form:

    VE = abs(Kp_complex*VT + j*(KI + Kp_complex*XL)*IT)
    VB = VE*FEX(KC*XadIfd/VE)
    VA = KJ * leadLag(clamp(voltageError, VIMIN, VIMAX))
    TA*dVR/dt = KA*(VA - min(KG*EFD_beforeSpeed, VGMAX)) - VR
    EFD_beforeSpeed = min(VR*VB, EFDMAX)
    EFD = EFD_beforeSpeed * optionalSpeed

VR has anti-windup bounds. TA=0 analytically eliminates the direct field
feedback loop, including the VGMAX branch. The field ceiling applies
after multiplication by VB and before speed scaling.

The source calculation includes potential-source phase and leakage
reactance, with GridDyn's existing synchronous-machine dq translation.
EXST3 has no excitation-stabilizer washout and exports VF=0. Its KG feedback
stays at the ST3 regulator's feedback point. EXST3 is not an ESST3A alias.

## Solver and generator integration

ExciterBlockDynamics provides residuals, derivatives, algebraic output,
analytic Jacobians, and root-driven anti-windup. Fixed-bound states are
projected when they reach a limit. A rearm margin keeps initialized bounds
off repeated roots. Explicit stepping uses substeps and a predictor/corrector
update.

ESAC3A retains its internal field state while a variable ceiling tightens
and the drive points outward. The bounded VE signal uses the current ceiling.
An inward drive resets the retained state to the current bound, and a
ceiling that relaxes past the retained state releases integration. Root
callbacks and explicit stepping apply the same retention and release rule.

Limiter transitions send the host's Jacobian-change alerts so the solver
refreshes its active equation branch. Signal availability is checked during
initialization. Equation callbacks accept finite numerical trial values;
they do not repeat physical signal-range validation inside SUNDIALS callbacks.

Fixed state slots are retained when blocks bypass. Those slots have zero
derivatives and their block outputs use the current input. The extra
feedback-filter slot remains inactive for IEEX2A.

All five models provide the external UEL/OEL routes. Type 2 and AC3 VF
exports include analytic state/input derivatives. AC3 and AC3A additionally
export VFE. Required machine signals are validated.

Initialization seeds filters at their inputs and derives the final reference
bias from the requested machine field voltage. AC3 initialization inverts
the rectifier and uses VA=VFE/(KR*EFD). A requested point below a field floor
or inconsistent with an active minimum gate is rejected. Regulator
upper-limit adjustments follow the existing default/strict initialization
policy.

## DYR and compact DYD schemas

Standard DYR counts and order match the published parameter tables and the
observed corpus records:

    IEEEX2 (16):
      TR KA TA TB TC VRMAX VRMIN KE TE KF TF1 TF2 E1 SE1 E2 SE2
    IEEX2A (15):
      TR KA TA TB TC VRMAX VRMIN KE TE KF TF1 E1 SE1 E2 SE2
    EXAC3 (22):
      TR TB TC KA TA VAMAX VAMIN TE KLV KR KF TF KN EFDN KC KD KE VLV
      E1 SE1 E2 SE2
    ESAC3A (22):
      TR TB TC KA TA VAMAX VAMIN TE VFEMIN KR KF TF KN EFDN KC KD KE VFEMAX
      E1 SE1 E2 SE2
    EXST3 (18):
      TR VIMAX VIMIN KJ TC TB KA TA VRMAX VRMIN KG KP KI EFDMAX KC XL VGMAX THETAPDEG

DYR shape is BUS 'MODEL' ID parameters /.
Compact DYD shape is MODEL BUS "BUS NAME" BASE_KV "ID" : parameters /;
names are case insensitive and parameter lines may continue.

Explicit GridDyn extensions append VFEMAX SPDMLT to EXAC3, or SPDMLT to
ESAC3A/EXST3. SPDMLT must be 0 or 1. Without an extension, speed scaling
is disabled. The EXAC3 extension requires both appended values.

Counts, complete numeric consumption, finite values, native model
parameters, and generator binding are validated before replacing an exciter.
Named-value trailers and missing defaults are rejected. General PSLF default
records such as the corpus's esac3a ... #9 def and vendor selector/trailer
layouts are not established by these explicit compact schemas. Published
PSLF speed conventions must be represented explicitly when translating a
vendor record.

## Validation

Component checks cover initialized residuals, cloning, the different damping
signals, negative/zero field behavior, nonlinear feedback, minimum gates,
field-current limits, rectifier derivatives, speed scaling, and zero-time
feedback-loop solutions. Analytic residual and feedback derivatives are
compared with finite differences.

DYR/DYD fixtures attach all five classes to IEEE14 GENROU generators and
exercise DAE and paired solver Jacobians. Scheduled reference increases and
restorations exercise dynamic and zero-time regulators. The inventory fixture
preserves all 148 source parameter sets while remapping their bus/machine to
one controller target; it is a reader/parameter audit, not a physical network
case. Malformed records verify that an existing controller survives rejection.

Dedicated component tests also exercise both regulator limits through root
entry and release, and verify that large finite solver voltage probes do not
throw after initialization. Generic factory stability sweeps exclude this
group: their inverter fixtures lack required field signals, and their
voltage bands are not tuned for these regulators. The dedicated reader
fixtures provide synchronous-machine coverage.

Review regressions check the Type 2 direct damping loop with nontrivial TC/TB
and active regulator bounds, literal zero limits, and saturation overflow.
AC3 checks use hand-calculated damping, lead-lag and gate rates and cover
variable-ceiling release and the separate VE/VFE limit units. EXST3 checks
exercise each feedback, field and regulator limit branch, speed scaling after
the field ceiling, and an independent complex-phasor source calculation.
Partitioned GENROU simulations preserve the operating point and process
scheduled reference changes with BasicODE and, when enabled, CVODE.

Local Windows Debug validation passed:

- GeneratorComponentTests: 455 passed, including all 20 dedicated native tests.
- FileReaderTests: 116 passed and 2 skipped, including all 6 dedicated reader tests.
- NetworkComponentTests: 94 passed.
- ModelComparisonTests: 113 passed.
- cpplint and clang-tidy checks of the changed C++ sources and new model headers passed.

These are local results; GitHub CI has not been run for this change.

Independent PSS/E/PSLF/Modelica trajectories and broader vendor record
variants remain validation work. These equation, derivative, and network-step
checks do not establish vendor trajectory parity.
