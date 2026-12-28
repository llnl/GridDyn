# Power-flow validation status and follow-ups

## Current status snapshot (2026-12-12)

This snapshot replaces the September 2026 convergence status. Checks used
freshly rebuilt Windows Debug or Release `gridDynMain` binaries and the command
shape `gridDynMain.exe <case> --powerflow-only --param=consoleprintlevel=warning
--powerflow-output=<case>.csv`, without other power-flow flags. A pass requires
a completed solver result and an energized output; an exit code of zero by
itself is not enough when the reader disconnects the whole network.

The reused Release build tree's embedded version banner still reports
`g036c0954-dirty (2026-10-10)` even though the C++ targets were rebuilt from
the current checkout for these runs. Refresh the generated version metadata
before using that banner to identify a future executable.

| Case / input                        | Current result                                                 | Notes                                                                                                                                                                                                                                      |
| ----------------------------------- | -------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| Texas7k 20210804 RAW, EPC, AUX      | Solves: 6,717 buses, 9,140 links                               | The EPC case no longer hangs. All three formats were run with default power-flow controls.                                                                                                                                                 |
| Texas7k 20220923 v35 RAW and AUX    | Both solve: 6,717 buses, 9,140 links                           | Current RAW/AUX readers and default controls complete the solve.                                                                                                                                                                           |
| Texas7k 2030 RAW                    | Solves: 7,132 buses, 9,555 links                               | The swing bus is 0.49% beyond its MW minimum and is accepted by the default 1% allowance. Strict 0% enforcement is expected to reject this case.                                                                                           |
| Texas7k 2030 AUX                    | Import fails                                                   | At line 15384, branch key `MATHIS 4 5_345.0` is ambiguous; use bus numbers or resolve the duplicate-name key.                                                                                                                              |
| Texas2k 2016 original AUX           | Solves with 2,000 buses, 3,206 links, and 544 generators       | Default controls and strict swing MW limits both pass. Maximum bus Q residual is 0.00002 MVAr.                                                                                                                                             |
| Texas2k summer-peak RAW and AUX     | Both solve with 2,751 buses, 5,344 links, and 1,099 generators | The AUX run also passes with strict swing MW limits. Solved voltages differ by at most 0.000005 pu and 0.0003 degrees.                                                                                                                     |
| ACTIVSg2000 RAW                     | Solves: 2,000 buses, 3,206 links                               | The prior KINSOL `-11` result is superseded.                                                                                                                                                                                               |
| ACTIVSg25k RAW and AUX              | Both solve: 25,000 buses, 32,230 links                         | Default shunt control is active. The RAW run completes through recovery after KINSOL iteration-limit/line-search reports; convergence quality and runtime remain worth improving.                                                          |
| SyntheticUSA MATPOWER, RAW, and EPC | All solve: 82,000 buses                                        | Current Release runs confirm all three formats. Each reports 104,130 links; the MATPOWER case includes the nine `dcline` records. RAW has 49,411 load/shunt objects, EPC has 49,409, and MATPOWER has 39,993 bus-level loads.              |
| Florida 42 GW RAW and MATPOWER      | Both solve: 5,658 buses, 9,078 links                           | The old MATPOWER timeout is superseded.                                                                                                                                                                                                    |
| Midwest24k RAW and AUX              | Both solve: 23,643 buses, 33,740 links                         | Default shunt coordination completes. Both formats report the LCC DC line blocked because the imported limits are minimum alpha `0°` and minimum gamma `90°`; the converged AC solution therefore does not include an active LCC transfer. |
| Memphis RAW, EPC, and AUX           | All solve with 993 buses and 188 generators                    | The AUX run also passes with strict swing MW limits. RAW has one extra 54–55 circuit record.                                                                                                                                               |

The ACTIVSg25k RAW result is a completed power flow, but should not be described
as a clean first-pass solve: the current default run logs KINSOL iteration and
line-search failures during control coordination, then finishes with a complete
25,000-bus result. Preserve a regression check for the final energized solution
and continue to improve the recovery path.

### Inputs that do not produce a standalone power flow

| Input                                | Observed result                                      | Interpretation                                                                                                                                                                                                                                                                                                                                       |
| ------------------------------------ | ---------------------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Texas2k 2016 with 2025 additions AUX | Planning input before transmission expansion         | The supplied branches form 305 islands, with 4,064.647 MW of load across 16 islands without generation. Use the published Summer Peak RAW or AUX for a solvable AC base case. See the [planning input analysis](https://github.com/LLNL/GridDyn/blob/main/docs/developer-guide/powerworld-aux-reader.md#texas2k-2025-transmission-expansion-inputs). |
| Texas7k 2030 AUX                     | Import rejected for an ambiguous bus-name branch key | The importer needs bus-number selectors or an explicit ambiguity diagnostic/recovery policy.                                                                                                                                                                                                                                                         |

### Remaining work

1. Resolve the Midwest24k converter-angle interpretation against the source
   case/tool. Decide whether `alpha_min=0°`, `gamma_min=90°` is invalid source
   data or a reader/model mapping issue, then verify the DC transfer, losses,
   and terminal reactive behavior when the link is enabled.
2. Support or clearly reject the Texas7k 2030 AUX branch selector that uses an
   ambiguous bus name.
3. Reduce ACTIVSg25k default-control recovery retries and retain full-case
   regressions for the other solved networks.
4. Keep the Texas v35 RAW/MATPOWER phase-shifter comparison and its reader
   regression coverage; the original nonfinite transformer-flow failure is
   resolved as described below.

## Resolved Texas v35 reader issue

`Modified_Versions\\Texas7k_20220923.RAW` (PSS/E v35) solves. The RAW reader
handles system-wide data, `@!` cards, generator `NREG`, branch field offsets,
and transformer winding offsets. The fixed phase-shifter result at bus 120439
agrees with MATPOWER within 0.0002 degrees and has a 0.00087 Mvar reactive
residual.

The first pre-Newton nonfinite state had been the link-flow contribution at
buses 120437 and 120439. Their shared transformer uses `TAB1=14`; the reader
had treated impedance-correction records as pairs and dropped continuation
cards instead of reading `T, Re(F), Im(F)` triples. It also retained the
terminating `0,0,0` padding triple as a zero-factor point, producing a 0.91183
correction factor instead of 1.06077. Ignoring that padding yields the
MATPOWER-equivalent reactance (`0.024737` pu).

The Texas v35 switched-shunt cards include an export-specific quoted identifier
and an additional control field. Guarded layout detection restores the supplied
initial shunt (for example, bus 120437 is `-85.9223` Mvar, matching the
MATPOWER initialization).

## Cross-case safeguards

- The command-line runner rejects completed simulations with nonfinite bus
  voltage magnitude or angle.
- A zero or negative voltage state in voltage-only convergence is normalized
  before the Newton update.
- Empty EPC DC-converter sections are explicitly skipped; the WSCC 9-bus EPC
  regression solves after that change.
- ACTIVSg v30, v31, and v32 179-bus RAW cases, negative phase-control cases,
  and three-winding-transformer regressions pass.

## ACTIVSg10k transformer comparison

The August 2026 RAW/EPC comparison imported 10,000 buses and 12,706 links in
both formats. All 300 three-winding transformer keys mapped one-to-one after
matching source and synthetic star-bus IDs. Maximum leg R/X difference was
`2.4e-6` pu, tap difference was about `1.1e-16`, and rating-A difference
was 0.05 MVA. Source rounding accounts for the observed differences.

For pairwise impedances, the star conversion is

```text
Z1 = (Z12 + Z13 - Z23) / 2
Z2 = (Z12 + Z23 - Z13) / 2
Z3 = (Z13 + Z23 - Z12) / 2
```

EPC winding taps are relative to winding nominal voltage. For a three-winding
leg, multiply the EPC tap by nominal kV divided by terminal base kV. For a
two-winding transformer, with `scale1` and `scale2` defined by those
ratios, the GridDyn tap is `EPC tap * scale1 / scale2` and impedance is
`EPC Z * scale2^2 * system base / transformer base`.

The RAW convergence fault came from assigning voltage-tap limits to a fixed
phase shifter with `COD=-3`. The reader must use `abs(COD)` for the
control family and the sign for manual operation. Impedance-correction tables
also affect the converted branch flows. The minimized regressions
`RawThreeWindingTransformerCreatesStarEquivalent` and
`RawNegativePhaseControlRetainsFixedTap` cover the two principal defects.
The historical full-case comparison found maximum voltage errors of
0.000743 pu for RAW and 0.002317 pu for EPC against the supplied MATPOWER
state. These results depend on the source case and solver configuration.

Independent winding-2/3 EPC correction tables, uncommon `CW=2/3` forms and
three-winding `CM=2` still need dedicated fixtures. Dynamic remote-voltage
control requires its own validation. The original investigation remains in
the Git history of `activsg10k-three-winding-investigation.md`.
