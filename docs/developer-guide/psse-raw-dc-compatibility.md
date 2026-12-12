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

## LCC power-flow diagnostics

Read these properties with `get <link-name>:<field>` in a GridDyn action script.

| Fields                                                   | Meaning                                                                                                                                                                                                                                                            |
| -------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| `dc_requested_mode`, `dc_control_mode`                   | Configured and active mode. Values are `rectifier_power`, `inverter_power`, `current`, or `blocked`.                                                                                                                                                               |
| `dc_requested_mw`, `dc_achieved_mw`                      | Requested DC power at the scheduled end and achieved power at that end. For a current order there is no requested MW and achieved MW is measured at the rectifier.                                                                                                 |
| `dc_requested_current`, `dc_current_order`, `dc_current` | Current in amps. These are the equivalent current at the voltage schedule, the current order after mode selection, and the achieved current. For an inverter MW order beyond the compounded-voltage power ceiling, the equivalent current is taken at the ceiling. |
| `dc_requested_voltage`, `dc_achieved_voltage`            | Scheduled and achieved compensated DC voltage in kV. The achieved value is inverter voltage plus compounding resistance times current.                                                                                                                             |
| `dc_limiting_condition`                                  | Active restrictions, including converter voltage, tap and angle limits, current curtailment, and low-voltage switching. A deenergized link reports its reason, such as `invalid_data` or `infeasible`.                                                             |

The station properties also report individual DC voltages, AC terminal MW and
MVAr, firing or extinction angles, and tap settings. Nominal maximum angles
are reported when exceeded.

## Case export

RAW v33 export writes supported LCC records with their control orders, line
resistance, and converter settings. GridDyn reports unsupported conversions
such as a scheduled MATPOWER line to RAW or a RAW v33 LCC with a valve drop.

MATPOWER export retains scheduled links' affine losses and terminal reactive
behavior. An energized physical LCC requires a solved operating point.
GridDyn exports this point as a scheduled equivalent with the solved AC MW
and fixed MVAr at each end. The export warning identifies the conversion.

## Validation

- `InputTests.PssERawLccResistiveLinePowerFlow` checks the inverter MW order,
  line and converter losses, reactive demand, and blocked operation.
- `InputTests.PssERawSkipsUnsupportedTwoTerminalDcAndReadsFollowingVsc` checks
  the diagnostic and a subsequent VSC terminal equivalent in the same file.
- Reference cases check maximum tap, minimum extinction angle, the current
  margin during low-voltage switching, and the compounded-voltage power
  ceiling. RAW and MATPOWER round-trip cases compare terminal MW, MVAr, and
  losses after solving the reloaded case.
- [SyntheticUSA](syntheticusa-compatibility.md) supplies nine LCC ties for
  system-scale validation.
