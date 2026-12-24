# PSLF MOTOR1 import boundary

MOTOR1 is now implemented as a dedicated transient induction-machine load,
with the corpus's twelve-field DYD schema and the same explicit normalized
DYR schema. Its native factory is `load/motor1_pslf`; the existing
`load/motor1` remains the one-slip-state model.

See [the six-model guide](six-additional-dynamic-models.md) for equations,
integration, tests, and remaining limitations.

## Corpus records and static equipment

`pslf/motor.dyd` has four MOTOR1 records at buses 5, 6, 7 and 8, with padded
machine ID `"m "`. They attach to negative-output generators in
`pslf/motor.epc`. Those buses also have separate ordinary loads. Import
converts each matching generator into one motor load, preserving its name,
user ID, status, real demand, and MVA base, and retaining ordinary loads.
Reactive demand is solved from the motor circuit.

```text
motor1 5 ! ! "m " : #9 2.5 0.2 0.005 0.65 1.5 2.0 0.05 0.3 0.7 10.0 0.0 999.0
```

| Position | Parameter | Meaning                                      |
| -------- | --------- | -------------------------------------------- |
| 1        | LS        | Synchronous reactance, pu                    |
| 2        | LP        | Transient reactance, pu                      |
| 3        | RA        | Stator resistance, pu                        |
| 4        | TPO       | Transient rotor time constant, seconds       |
| 5        | H         | Inertia, seconds on motor base               |
| 6        | D         | Shaft-load speed exponent                    |
| 7        | SE1       | Saturation at 1.0 pu for the accepted prefix |
| 8        | SE2       | Saturation at 1.2 pu for the accepted prefix |
| 9        | VT        | Undervoltage pickup threshold, pu            |
| 10       | TV        | Undervoltage pickup delay, seconds           |
| 11       | FT        | Absolute frequency deviation threshold, Hz   |
| 12       | TF        | Frequency pickup delay, seconds              |

H differs across the four records; the first parameter is LS. Zero trip
thresholds and delays of 999 seconds disable the corresponding protection.
Recovery before the delay expires resets pickup. Trips latch until dynamic
reinitialization; automatic reconnection is outside this implementation.

## Verification and remaining compatibility work

Tests cover explicit parameter mapping in both formats, padded IDs, carrier
conversion without doubled demand, machine-base scaling, equilibrium,
Jacobians, local and DAE timer events, and short dynamic runs. A portable
eight-bus EPC/four-MOTOR1 fixture derives from the original corpus, retains
the supplied machine/governor records, uses default excitation for EXST1,
and omits WLWSCC characteristic replacements. The original full DYD exposes the
existing EXST1 TR=0 import gap in its other controllers.

The [PowerWorld MOTOR1 reference](https://www.powerworld.com/WebHelp/Content/TransientModels_HTML/Machine%20Model%20MOTOR1.htm)
also lists modern reconnection, initialization, subtransient, and time-step
fields. Those trailers and their source-version defaults are not accepted
by the twelve-field reader. Independent PSLF trajectories and the complete
original controller configuration remain follow-up validation work.
