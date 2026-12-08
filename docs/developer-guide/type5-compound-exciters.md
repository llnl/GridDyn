# IEEET5, IEET5A, IEEEX3, EXST2, and EXST2A

These native exciters cover 61 remaining Base.dyr records: 26 IEEET5,
8 IEET5A, 6 IEEEX3, 20 EXST2, and 1 EXST2A. The implementation retains
the different regulator, source, contact, and field-limit connections.

## Equation references

The C++ equations were written for GridDyn from these published diagrams
and parameter tables, retrieved December 7, 2026:

- [PowerWorld IEEET5](https://www.powerworld.com/WebHelp/Content/TransientModels_HTML/Exciter%20IEEET5.htm)
- [PowerWorld IEET5A](https://www.powerworld.com/WebHelp/Content/TransientModels_HTML/Exciter%20IEET5A.htm)
- [PowerWorld IEEEX3](https://www.powerworld.com/WebHelp/Content/TransientModels_HTML/Exciter%20IEEEX3.htm)
- [PowerWorld EXST2](https://www.powerworld.com/WebHelp/Content/TransientModels_HTML/Exciter%20EXST2.htm)
- [PowerWorld EXST2A](https://www.powerworld.com/WebHelp/Content/TransientModels_HTML/Exciter%20EXST2A.htm)
- NEPLAN Exciters manual, printed pages 95-96 (EXST2A), 106-107 (IEEET5),
  112-113 (IEEEX3), and 120 (IEET5A).

These are diagram-based implementations. No exact executable source was
found in the checked local OpenIPSL, ANDES, GridKit, or PowerDynamics
libraries. Independent vendor trajectories remain unverified.

## Type 5 rheostat and lag regulator

Let error be reference plus stabilizer and UEL actions, minus sensed voltage
and OEL action. IEEET5 uses a continuously driven, bounded rheostat:

```text
dVRH/dt = error/TRH
```

Its fast contacts select VRMAX for error >= KV and VRMIN for error <= -KV.
Within those thresholds the field loop uses VRH. There is no Type 4 KR
deadband in IEEET5.

IEET5A instead uses:

```text
TRH*dVRH/dt = KA*error - VRH    if TRH > 0
dVRH/dt = KA*error             if TRH == 0
contactError = initialSensedVoltage - sensedVoltage
```

IEET5A fast contacts and the branch selection use contactError. Reference
and limiter changes drive its main regulator without changing the retained
initial sensing voltage. Positive TRH is a lag; zero TRH selects the KA/s
integrator shown in the PowerWorld diagram. Both regulators use GridDyn's
shared non-windup retention at VRMIN/VRMAX and release on inward drive.

The field loop is:

```text
TE*dUF/dt = selectedVR - effectiveKE*UF - saturationVoltage(UF)
IEEET5: EFD = UF
IEET5A: EFD = clamp(UF, EFDMIN, EFDMAX)
```

IEET5A's field-output limiter is after the internal field block, matching
both reference diagrams. Its saturation and KE feedback use UF before
that limiter; UF can continue integrating while EFD is clipped.
Saturation uses the NEPLAN cutoff quadratic feedback-voltage convention,
calibrated at E1*SE1 and E2*SE2. SE2=0 disables the curve.

Zero KE and VRMAX records use GridDyn's established DC-exciter automatic
initialization convention:

```text
if VRMAX == 0:
    effectiveVRMAX = saturationVoltage(E2) + max(KE, 0)*E2
    effectiveVRMIN = -effectiveVRMAX
if KE == 0:
    effectiveKE = (effectiveVRMAX/10 - saturationVoltage(initialUF))/initialUF
```

The retrieved Type 5 diagrams do not specify these automatic-value rules.
They are an explicit compatibility choice, and exact PSS/E parity for
these branches remains pending. Imported KE/VRMAX/VRMIN are preserved;
effective values are available as ke_effective, vrmax_effective, and
vrmin_effective. Automatic KE requires positive initial UF.

Initialization seeds VRH from the field feedback. IEEET5 and the IEET5A
integrator branch start with zero error. IEET5A's lag branch starts with
error=VRH/KA and records the initial sensing voltage for its contacts.

## Compound sources and regulator connections

The compound source uses actual machine dq voltage/current inputs, through
GridDyn's existing coordinate-conversion helper:

```text
VE = abs(KP*VT + j*KI*IT)
IEEEX3: VB = clamp(sqrt(max(0, VE^2 - (0.78*XadIfd)^2)), 0, VBMAX)
EXST2 / EXST2A: VB = VE * F(KC*XadIfd/VE)
```

F is the shared IEEE piecewise rectifier characteristic. If KP=KI=0,
EXST2 and EXST2A use VB=1, as specified by the PowerWorld diagrams.
Otherwise a zero source remains zero. Initialization rejects a missing
EXST2A source rather than dividing by zero.

Sensed voltage passes through TR, with TR=0 bypass. Field washout is
VF=KF*(UF-xF)/TF with TF*dxF/dt=UF-xF. The regulator input is the voltage
error minus VF, optionally passed through (1+s*TC)/(1+s*TB) for ST2 models.
TA*dVR/dt=KA*drive-VR has non-windup VRMIN/VRMAX limits; TA=0 uses a bounded
direct gain. The field equations differ:

```text
IEEEX3: TE*dUF/dt = VR + VB - KE*UF
EXST2:  TE*dUF/dt = VR + VB - KE*UF
EXST2A: TE*dUF/dt = VR * VB - KE*UF
```

IEEEX3 limits VB before the summation. Existing IEEET3 limits the
regulator-plus-source sum, so these names are separate native models.
EXST2 and EXST2A retain UF in [0, EFDMAX] with non-windup state limits.
IEEEX3 retains UF at a zero lower bound and has no field-output ceiling.
The zero lower bound follows the PowerWorld field-block diagram; the
simplified NEPLAN diagram omits this marking. All three reject negative
initial field voltage. VBMAX belongs only to IEEEX3; KC, EFDMAX, TB, and TC
belong only to the ST2 variants. Other variants reject those parameters.

Explicit compound-model integration limits substeps using both time
constants and a bound on the field/regulator/washout loop's Jacobian row
sums. This includes the actual source multiplier for EXST2A and the direct
KA feedback when TA=0. Time constants alone can miss the much faster
closed-loop response of a high-gain bypassed regulator.

All five accept routed additive UEL/OEL actions using GridDyn's host sign
convention: positive UEL raises excitation, and positive OEL lowers it.
The compound models export VF and its derivatives as STABILIZING feedback.
The Type 5 models export zero stabilizing feedback. None exports ST7C VFB.

## Reader schemas

Strict DYR and explicit GridDyn compact DYD layouts use:

```text
IEEET5 (10): TRH KV VRMAX VRMIN TE KE E1 SE1 E2 SE2
IEET5A (13): KA TRH KV VRMAX VRMIN TE KE E1 SE1 E2 SE2 EFDMAX EFDMIN
IEEEX3 (12): TR KA TA VRMAX VRMIN TE KF TF KP KI VBMAX KE
EXST2 / EXST2A (13): TR KA TA VRMAX VRMIN KE TE KF TF KP KI KC EFDMAX
```

The source PSS/E ST2 records have no TB/TC parameters. GridDyn permits an
explicit appended TB TC pair in DYR and compact DYD, following the extended
PowerWorld/PSLF diagram. One-field extensions are rejected. TB is the
denominator and TC the numerator, as shown in the diagram; the PowerWorld
parameter-table descriptions of these two constants are reversed.

General vendor DYD ordering, selectors, trailers, and parameter-free `def`
records are not inferred. Unsupported compact payloads produce the existing
import diagnostic. Invalid numeric values, time constants, saturation fits,
or bounds are rejected before replacing an existing exciter.

## Validation

Tests check all 61 corpus records individually, including every imported
parameter and the padded EXST2 spelling. Portable GENROU network fixtures
exercise DYR/DYD attachment, initialization residuals, DAE and partitioned
Jacobians, integration, reference events, and routed UEL/OEL pickup/release.

Component tests check independent analytic step solutions, all rectifier
regions, source clipping before summation, additive versus multiplicative
field drive, zero-time bypasses, IEET5A contact sensing and output windup,
automatic initialization, IEEEX3's zero field floor, rejection of parameters
from other variants, and limiter retention/release. High-gain bypass tests
compare explicit integration against an independent closed-loop analytic
response. Analytic Jacobians
are checked against finite differences across states and machine inputs.
These checks establish the implemented equations and integration behavior;
they do not establish independent PSS/E or PSLF trajectory equivalence.
