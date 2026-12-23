# IEELBL bus-load DYR import

GridDyn accepts the PSS/E bus-scoped IEEL record:

```text
10 'IEELBL' 'BL' A1 A2 A3 A4 A5 A6 A7 A8 N1 N2 N3 N4 N5 N6 /
```

The bus number must be positive and identify an existing network bus. `BL`
identifies the bus-load scope; it is not an individual load's equipment ID.
Read the static network before its DYR file. Exactly 14 finite parameters are
required, with the same order and equations as the existing IEELAL path:

```text
P = P0 * (A1*V^N1 + A2*V^N2 + A3*V^N3) * (1 + A7*(f - 1))
Q = Q0 * (A4*V^N4 + A5*V^N5 + A6*V^N6) * (1 + A8*(f - 1))
```

Voltage and frequency are in system per unit. This is a reader extension;
the IEEL equations are unchanged. The existing factory selects an exact ZIP,
frequency-dependent, or general IEEL representation for the supplied curve.

## Scope and precedence

IEELBL applies to all eligible ordinary loads on the selected bus. It retains
their names, equipment IDs, demand bases, and enabled/connected states.
Fixed shunts, controlled shunts, and existing specialized dynamic loads retain
their own behavior.

Scope resolution uses the load's actual parent bus. Before power-flow
initialization, its cached secondary-object bus pointer can still refer to the
default bus; using that cache would silently miss a bus-specific record.

DYR collects IEELAL/IEELBL templates before applying them. Bus-specific IEELBL
overrides the system-wide IEELAL template regardless of their order in the same
file. Repeated records at the same scope use the last supplied parameters.
Separate dynamic files continue to apply in load order; a later file can change
the characteristic assigned by an earlier file. Assignment after dynamic
initialization is rejected by the existing load-template validation.

```text
0 'IEELAL' '*' 1 0 0 1 0 0 0 0 2 0 0 2 0 0 /
10 'IEELBL' BL 0 1 0 1 0 0 0 0 2 1 0 2 1 0 /
```

This makes bus 10's active demand proportional to voltage and its reactive
demand proportional to voltage squared. Other ordinary loads receive the
all-load impedance characteristic. Reversing the two records produces the
same assignments.

## Validation

`LoadModelReaderTests.Ieelbl*` in `FileReaderTests` covers bus scope, multiple
loads, disconnected-load demand, identity preservation, fixed/controlled
shunts, an existing motor, both record orders, general voltage/frequency
response, and invalid counts, values, bus numbers and scope IDs.

The portable tests cover all four parameter sets found in the external
`interpss/psse/v30/Bus200/200bus-gen-0805.dyr` file: 43 current/impedance,
42 impedance, 13 mixed current/power, and 11 mixed impedance/current records.
Set `GRIDDYN_IEELBL_DYR` to that file to also run the external test, which
extracts and imports all 109 IEELBL cards against matching buses. This isolates
IEELBL from the unrelated unsupported models in that DYR file; it does not
claim full Bus200 dynamics compatibility.

All five IEELBL tests pass, including the external 109-card test with voltage
changed to 1.1 pu. The subsequent controller implementation follow-up's
complete reader suite passed 157 tests and skipped two optional ACTIVSg10k AUX
tests. See the [controller validation summary](https://github.com/LLNL/GridDyn/blob/main/docs/developer-guide/wsieg1-wehgov-esac8b-models.md#references-and-validation)
for the current build and regression evidence.

```powershell
$env:GRIDDYN_IEELBL_DYR = 'C:\data\Documents\codeProjects\griddyn_test_cases\interpss\psse\v30\Bus200\200bus-gen-0805.dyr'
.\build\bin\Debug\FileReaderTests.exe --gtest_filter=LoadModelReaderTests.Ieelbl*
```

The [PowerWorld IEEL parameter reference](https://www.powerworld.com/WebHelp/Content/TransientModels_HTML/Load%20Characteristic%20IEEL.htm)
documents the characteristic. Its optional component-composition `Pfs` field
is outside the standalone 14-parameter PSS/E record supported here.
