# PSLF MOTOR1 DYD reader assessment

The corpus MOTOR1 records need an exact transient induction-machine model
before a faithful reader can attach them. GridDyn's native load registration
`motor1` is a one-slip-state model and does not establish PSLF MOTOR1
compatibility. This corrects the earlier coverage audit's characterization of
MOTOR1 as only a missing load-reader route.

## Corpus records and static equipment

`pslf/motor.dyd` has four records at buses 5, 6, 7 and 8, each with machine ID
`"m "`. They attach to **negative-output generators** in `pslf/motor.epc`,
not to that file's ordinary loads. The static case contains both kinds of
equipment at those buses. Replacing the ordinary load or adding a motor while
retaining the negative-output generator would model the wrong demand.

The observed record has this 12-parameter prefix:

```text
motor1 5 ! ! "m " : #9 2.5 0.2 0.005 0.65 1.5 2.0 0.05 0.3 0.7 10.0 0.0 999.0
```

| Position | Parameter | Meaning                                           | Bus 5 value |
| -------- | --------- | ------------------------------------------------- | ----------: |
| 1        | Ls        | Synchronous reactance, pu                         |         2.5 |
| 2        | Lp        | Transient reactance, pu                           |         0.2 |
| 3        | Ra        | Stator resistance, pu                             |       0.005 |
| 4        | Tpo       | Transient rotor time constant, seconds            |        0.65 |
| 5        | H         | Inertia constant, seconds                         |         1.5 |
| 6        | D         | Damping parameter                                 |         2.0 |
| 7        | SE1       | Saturation factor at the first reference voltage  |        0.05 |
| 8        | SE2       | Saturation factor at the second reference voltage |         0.3 |
| 9        | VT        | Undervoltage trip threshold, pu                   |         0.7 |
| 10       | TV        | Undervoltage pickup delay, seconds                |        10.0 |
| 11       | FT        | Frequency-deviation trip threshold, Hz            |         0.0 |
| 12       | Tf        | Frequency pickup delay, seconds                   |       999.0 |

The other three records change H to 1.0, 0.5 and 1.0. The first parameter is
Ls, **not inertia**. The native motor's `r1/x1/xm` circuit parameters are also
not this record's direct Ls/Lp/Ra/Tpo inputs.

The [PowerWorld MOTOR1 reference](https://www.powerworld.com/WebHelp/Content/TransientModels_HTML/Machine%20Model%20MOTOR1.htm)
provides the parameter table and block diagram. Its current table additionally
lists reconnection, initialization, subtransient and time-subdivision fields.
Those values are absent from this older corpus record. Their source-version
defaults and the saturation reference voltages must be established explicitly
before extending the accepted schema. The
[CIMTR4 reference](https://www.powerworld.com/WebHelp/Content/TransientModels_HTML/Machine%20Model%20CIMTR4.htm)
has a different parameter order and five-state formulation; it is not a
positional alias for this MOTOR1 prefix.

## Existing GridDyn components

| Component                | Useful existing behavior                                  | Remaining mismatch                                                                                                                      |
| ------------------------ | --------------------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------- |
| MotorLoad (`motor1`)     | Slip dynamics and algebraic voltage/slip power            | No transient rotor EMF states, saturation, or this trip schema; circuit inputs differ.                                                  |
| MotorLoad3               | Transient rotor EMFs, slip, and algebraic stator currents | Needs exact direct-parameter mapping, MOTOR1 saturation/damping/initialization and protection semantics.                                |
| MotorLoad5 / CIM5 / CIM6 | Transient/subtransient circuits and saturation            | Different state/parameter conventions; a small artificial subtransient time constant is not an exact three-state MOTOR1 implementation. |
| WECCMotor3               | Direct Ls/Lp inputs and delayed undervoltage protection   | Uses the five-state CMPLDW formulation and different torque/protection parameters; lacks this frequency-trip mapping.                   |

## Proposed implementation boundary

1. Define an exact MOTOR1 machine model with the observed transient rotor and
   speed/slip states. Resolve saturation, D, initialization and source-version
   trip defaults from the reference diagram/manual; reuse motor utilities where
   the equations agree.
2. Keep the matched static generator as the equipment carrier where practical.
   This preserves machine ID, MVA base, negative P/Q operating point and later
   model references. A conversion to a load would need an explicit association
   and removal of the original generator to avoid double counting.
3. Add a dedicated DYD handler for the documented 12-field schema, finite-value
   and physical-parameter validation, bus/name matching, and trimmed machine
   ID. Do not route the payload through a synchronous-machine loader or a
   generic `load/motor1` constructor.
4. Implement delayed voltage/frequency tripping and the documented disabled
   conventions. Keep reconnection/subtransient extensions outside the initial
   scope until their version/default rules are supported.
5. Extract a portable motor-only static/dynamic fixture from the paired EPC/DYD
   files. Verify machine/load association and MVA scaling, initialized P/Q,
   equilibrium residuals/Jacobian, voltage-step response, saturation, trip timer
   reset and pickup, and absence of doubled demand. Then compare independent
   trajectories and rerun the four-motor case.

No MOTOR1 reader mapping is added by the IEELBL change: the existing native
load equations cannot faithfully represent these four records. The work is a
new exact machine model plus reader integration, rather than parameter wiring
alone.
