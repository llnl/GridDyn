# Six additional dynamic models

Source builds now implement **URST5T, EXDC1, GENTPF, MOTOR1, CIMTR2, and
CIM5BL**, with native factories, parameter/state descriptions, and explicit
positional DYR/DYD import. This completes the six-model implementation wave;
it does not establish parity with every vendor version or original case.

## Import schemas

DYR uses `bus 'MODEL' 'id' parameters /`. DYD uses
`model bus name base "id" : #selector parameters`. Machine IDs are matched
after removing quotes and trimming padding. These schemas require the exact
parameter count and finite values; unsupported trailers and `def` profiles
are rejected instead of silently supplying source-version defaults.

| Model  | Parameters in positional order                                                    | Native factory   |
| ------ | --------------------------------------------------------------------------------- | ---------------- |
| URST5T | TR TC1 TB1 TC2 TB2 KR VRMAX VRMIN T1 KC                                           | exciter/urst5t   |
| EXDC1  | TR KA TA TB TC VRMAX VRMIN KE TE KF TF1 TF2 E1 SE1 E2 SE2                         | exciter/exdc1    |
| GENTPF | TDOP TDOPP TQOP TQOPP H D XD XQ XDP XQP XDPP XQPP XL S10 S12 RA RCOMP XCOMP ACCEL | genmodel/gentpf  |
| MOTOR1 | LS LP RA TPO H D SE1 SE2 VT TV FT TF                                              | load/motor1_pslf |
| CIMTR2 | TP TPP H X XP XPP XL E1 SE1 E2 SE2 D                                              | load/cimtr2      |
| CIM5BL | IT RA XA XM R1 X1 R2 X2 E1 SE1 E2 SE2 MBASE PMULT H VI TI TB D TNOM               | load/cim5bl      |

GENTPF's nineteen-field layout is the explicit PSLF layout, also accepted
through normalized DYR input. It is not a claim that all PSS/E GENTPF
versions use this layout. MOTOR1's twelve-field layout is the older corpus
prefix; the existing native `load/motor1` retains its one-slip-state model.

## Exciters and synchronous machine

URST5T specializes the existing ST5B block machinery with its own output
topology. Only the two main lead-lags are active. The voltage-limited firing
lag produces `F`, then `EFD = F - KC*IFD`; initialization solves for `F` with
that drop included. Unused ST5B filter slots remain frozen so the solver
layout is fixed. Synchronous-machine voltage and field-current inputs are
required. URST5T has dedicated GENROU integration tests because the generic
legacy exciter sweep uses a machine without those signals.

EXDC1 uses measured voltage, optional TB/TC lead-lag, a bounded regulator,
field lag with quadratic saturation, and rate feedback through TF1 and
optional TF2. The extra field in the corpus is **TF2, not a selector**.
Field output is multiplied by machine speed. TA and TE must be positive;
TR, TB/TC, and inactive feedback blocks support documented bypasses.
Initial regulator limits follow GridDyn's strict/default limit policy;
effective limits may expand to admit the operating point while imported
VRMAX/VRMIN parameters remain unchanged. PSLF automatic KE/limit conventions
beyond this policy still need independent vendor validation.

GENTPF specializes the native GENTPJ equations with `Kis=0`, the Type-F
relationship documented in OpenIPSL. Nonzero Kis is rejected. RCOMP/XCOMP
create a native IEEE voltage compensator. Imported XD and RA take precedence
over static ZSOURCE values copied during generator attachment. ACCEL is
retained as initialization metadata; GridDyn uses its own initialization
solver, so it does not reproduce a vendor iteration-control algorithm.

## Induction machines and equipment association

MOTOR1 and CIMTR2 convert the matched negative-output generator into one
induction load, retaining its name, user ID, demand, status, and machine MVA
base. CIMTR2 takes stator resistance from that generator. Ordinary bus loads
remain separate. CIM5BL replaces only the matching ordinary load ID; fixed
shunts and controlled/dynamic loads are rejected. MBASE=0 derives the motor
base from PMULT times the imported MW demand.

Power flow solves stator currents and rotor equilibrium at the imported
real demand. Reactive demand follows the induction circuit; the imported
static Q is not imposed independently on the machine. Dynamic shaft torque
is derived from that equilibrium, with speed dependence `(1-slip)^D`.
Native standstill initialization uses TNOM when specified.

The shared engine uses three rotor states when TPP=0 and five when TPP>0,
plus two protection timers. For the five-state case, Ekr/Eki are rotor-cage
voltages, not direct subtransient terminal voltages. With
`C=XP-XL`, `b=(XP-XPP)/C`, and `a=1-b`:

```text
Epp = a*Ep + b*Ek
Ur = Epr - Ekr - C*Ii
Ui = Epi - Eki + C*Ir
g = SE(abs(Epp))/abs(Epp)
dEpr = wb*slip*Epi - (Epr + (X-XP)*(Ii+b*Ur/C) - Eppi*g)/TP
dEpi = -wb*slip*Epr - (Epi - (X-XP)*(Ir-b*Ui/C) + Eppr*g)/TP
dEkr = wb*slip*Eki + Ur/TPP
dEki = -wb*slip*Ekr + Ui/TPP
dSlip = (Tnom*(1-slip)^D - Eppr*Ir - Eppi*Ii)/(2H)
```

Stator currents satisfy `Vi=Eppi+RA*Ii+XPP*Ir` and
`Vr=Eppr+RA*Ir-XPP*Ii`. The three-state reduction uses Epp=Ep and XPP=XP,
without artificial small time constants. MOTOR1 saturation reference
voltages are 1.0/1.2 for the accepted prefix. CIMTR2/CIM5BL retain their
explicit E1/E2 points. CIM5BL IT=1/2 derives the two published rotor-circuit
variants; Type B has XPP=XP and therefore b=0 while retaining cage states.

MOTOR1 implements independent delayed undervoltage and absolute frequency
deviation pickup. FT is Hz; zero thresholds or delays of 999 seconds disable
the corresponding protection. Recovery before pickup completion resets
that timer. CIM5BL TI and TB are cycles: after TI, breaker commitment
survives voltage recovery until TB expires. Tripping is latched, sets P/Q
output to zero, and freezes internal dynamics while preserving state count.
Root events reinitialize from post-event timer states. Local explicit RK2
steps split at protection deadlines. Automatic reconnection is outside scope.

## Validation and remaining work

Tests cover every imported parameter in both formats, padded equipment IDs,
load preservation and generator removal, invalid records, cloning,
equilibrium and finite-difference Jacobians, independent rotor/stator values,
an analytical EXDC1 reference step, protection pickup/reset/latching, and
power-flow/dynamic integration. IEEE14 GENROU fixtures exercise both exciters
and GENTPF. `motor1_network.epc` and its DYD companion derive from
`griddyn_test_cases/pslf/motor.epc` and `motor.dyd`; the fixture retains the
static network, four MOTOR1 records, and supplied machine/governor records.
EXST1 TR=0 and WLWSCC records are omitted; those machines use default
excitation, and ordinary loads retain their characteristics. The EPC solver
tolerance is tightened for residual checks.

The original full DYD also exposes the existing EXST1 TR=0 import gap.

Build/test logs and the refreshed corpus inventory are generated locally in
`output/six-model-integration`. MSVC/Ninja Debug validation passed the full
generator suite (559 tests), network suite (130 tests), and reader suite
(237 passed, four optional external-case tests skipped). The six-model reader
checks also passed after the final state-metadata adjustment. New/updated
model files pass clang-format checks, and `git diff --check` is clean.

Broader vendor trajectories, full AESO cases,
modern MOTOR1 trailers/reconnection, and source-version default profiles
remain separate validation or implementation work.

The refreshed inventory has **555 missing DYR records in 23 names** and
**11 missing DYD records in 7 names**, down from 573/26 and 21/10. Counts
exclude out-of-service records and exact-byte duplicate files, but count
the overlapping AESO v32/v33 exports separately. They measure name dispatch,
not whole-case or trajectory compatibility. Next priorities are REXSYS and
EX2000 reference collection, followed by WSHYGP/WSHYDD/PIDGOV and the
remaining governor variants; see [the priority list](dyr-dyd-next-models-2026-12.md).

## Equation and schema references

- OpenIPSL `Electrical/Controls/PSSE/ES/URST5T.mo` and its matching SMIB test.
- OpenIPSL `Electrical/Machines/PSSE/GENTPJ.mo` (Type-F/Kis=0 relationship).
- OpenIPSL `Electrical/Machines/PSSE/CIM5.mo` and `NonElectrical/Functions/SE.mo`.
- GridKit `Model/PhasorDynamics/Exciter/EXDC1/README.md` (equation documentation).
- PowerWorld [EXDC1](https://www.powerworld.com/WebHelp/Content/TransientModels_HTML/Exciter%20EXDC1.htm),
  [GENTPF](https://www.powerworld.com/WebHelp/Content/TransientModels_HTML/Machine%20Model%20GENTPF.htm),
  [CIMTR2](https://www.powerworld.com/WebHelp/Content/TransientModels_HTML/Machine%20Model%20CIMTR2.htm),
  [CIM5](https://www.powerworld.com/WebHelp/Content/TransientModels_HTML/Machine%20Model%20CIM5.htm),
  and [MOTOR1](https://www.powerworld.com/WebHelp/Content/TransientModels_HTML/Machine%20Model%20MOTOR1.htm)
  parameter tables/block diagrams, cached in the local validation output.
