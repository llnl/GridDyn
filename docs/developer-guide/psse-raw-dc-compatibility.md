# PSS/E RAW DC power-flow support

| RAW section                                                       | GridDyn model      | Power-flow behavior                                                                                                    |
| ----------------------------------------------------------------- | ------------------ | ---------------------------------------------------------------------------------------------------------------------- |
| `BEGIN TWO-TERMINAL DC DATA` or `BEGIN TWO-TERMINAL DC LINE DATA` | `links::LccDcLine` | Bridge and line equations determine terminal MW and MVAr, including resistive loss and commutation overlap.            |
| `BEGIN VOLTAGE SOURCE CONVERTER DATA` or `BEGIN VSC DC LINE DATA` | `links::RawDcLine` | A terminal equivalent starts at zero active transfer and can regulate AC voltage at an eligible PQ terminal in mode 1. |

Two-terminal LCC records support blocked, MW-order, and ampere-order control.
GridDyn skips records requiring capacitor commutation, remote angle measurement,
or remote tap control and reports the affected line. Multiterminal DC import
and dedicated HVDC dynamics require additional models.

The VSC terminal equivalent carries the loss slope and rating. The loss
intercept and reactive limit fields appear in the link description. When
several VSC terminals regulate the same PQ bus, GridDyn assigns the voltage
equation to the first eligible terminal. Physical VSC import with nonzero
active control, converter losses, and enforcement of terminal limits remains
open work.

MATPOWER's `mpc.dcline` uses `links::RawDcLine` for its scheduled transfer,
affine losses, and terminal reactive limits. That table supplies the data
for an AC-terminal equivalent.

## Validation

- `InputTests.PssERawLccResistiveLinePowerFlow` checks the inverter MW order,
  line and converter losses, reactive demand, and blocked operation.
- `InputTests.PssERawSkipsUnsupportedTwoTerminalDcAndReadsFollowingVsc` checks
  the diagnostic and a subsequent VSC terminal equivalent in the same file.
- [SyntheticUSA](syntheticusa-compatibility.md) supplies nine LCC ties for
  system-scale validation.
