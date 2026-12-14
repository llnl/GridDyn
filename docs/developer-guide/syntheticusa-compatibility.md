# SyntheticUSA PSS/E compatibility assessment

## Scope and source files

This assessment covers the static SyntheticUSA package supplied at
`C:\Users\phlpt\Documents\test_cases\SyntheticUSA`. It contains the PSS/E v33
`SyntheticUSA.RAW`, a PowerWorld `SyntheticUSA.EPC` reference, and matching
`.pwb`/`.pwd` files. `case_SyntheticUSA.m` is the available MATPOWER reference.
There is no DYR file or other dynamic-model data, so this case is a
power-flow/topology compatibility target only; it must not be represented as a
dynamic simulation reference.

GridDyn's import/validation path is `SyntheticUSA.RAW`. The EPC, PWB, PWD, and
MATPOWER files are independent reference representations for comparing the
imported topology and solved state.

## Static inventory

| Item                        | Source count | GridDyn requirement                                                                                |
| --------------------------- | -----------: | -------------------------------------------------------------------------------------------------- |
| Terminal buses              |       79,600 | Standard PSS/E v33 bus import.                                                                     |
| Loads                       |       44,430 | Standard ZIP/load import and bus attachment.                                                       |
| Fixed shunts                |          916 | Fixed-shunt import.                                                                                |
| Generators                  |       13,419 | Standard generator, reactive-limit, and voltage-control import.                                    |
| AC branches                 |       83,425 | Standard branch import.                                                                            |
| Two-winding transformers    |       13,496 | Transformer impedance, rating, tap, phase shift, and control import.                               |
| Three-winding transformers  |        2,400 | Delta-to-star expansion into three transformer legs.                                               |
| Areas / zones / owners      |  76 / 28 / 1 | Metadata or transfer-control preservation where applicable; not new AC elements.                   |
| Two-terminal DC links       |            9 | `LccDcLine` import with converter reactive demand and resistive DC losses.                         |
| Impedance-correction tables |            4 | Existing interpolation support, including all referenced transformer table IDs.                    |
| Switched shunts             |        4,065 | Existing v33 switched-shunt parsing, block expansion, control mode, and initial `BINIT` treatment. |

The RAW therefore contains 79,600 terminal buses and 83,425 ordinary AC
branches. Adding 13,496 two-winding transformer links and three legs for each
of the 2,400 three-winding units gives the 82,000-bus, 104,121-branch topology
in `case_SyntheticUSA.m`.

The VSC DC, multi-terminal DC, multi-section-line, FACTS, and GNE sections are
empty. No unsupported nonempty RAW section was found. The nonempty
two-terminal-DC section spans 27 physical lines because PSS/E encodes each of
the nine links as one DC-line record plus two converter records.

## Current power-flow status (2026-12-12)

Fresh Windows Release runs of the MATPOWER, RAW, and EPC files all complete
power flow with the default settings. Each solution contains 82,000 energized
AC buses and 104,130 links; the RAW and EPC paths no longer report skipped DC
converter records or disconnected DC terminal buses. SyntheticUSA has no
dynamic-model file, so this remains a static power-flow and topology target.

| Input                 | Current result | Imported network                                                          | Notes                                                                                         |
| --------------------- | -------------- | ------------------------------------------------------------------------- | --------------------------------------------------------------------------------------------- |
| `case_SyntheticUSA.m` | Solves         | 82,000 buses, 104,130 links, 13,419 generators, 39,993 loads              | The MATPOWER reader now imports the nine `mpc.dcline` records.                                |
| `SyntheticUSA.RAW`    | Solves         | 82,000 buses, 104,130 links, 13,419 generators, 49,411 load/shunt objects | Default run accepts the swing-bus result 0.077% beyond its MW maximum under the 1% allowance. |
| `SyntheticUSA.EPC`    | Solves         | 82,000 buses, 104,130 links, 13,419 generators, 49,409 load/shunt objects | Default run accepts the swing-bus result 0.116% beyond its MW maximum under the 1% allowance. |

These results supersede the earlier failures below. The run command was
`gridDynMain.exe <case> --powerflow-only --param=consoleprintlevel=warning
--powerflow-output=<case>.csv`; no special power-flow flags were supplied.

### Historical failure diagnosis (2026-10-19; superseded)

The earlier MATPOWER case solved while the RAW and EPC cases failed in KINSOL
with `-11`. Tests that removed the nine RAW DC records or cleared all generator
`IREG` fields did not resolve those failures. The EPC reader also skipped its
nonempty DC-converter section at that time. Those observations predate the
current DC reader/model and power-flow changes and are no longer current run
status.

The MATPOWER and RAW imports both report 82,000 AC buses, but their bus-ID sets
are not identical: 300 generated RAW star buses (81702–82001) have no
MATPOWER ID, and 300 IDs appear only in MATPOWER (including IDs such as
2010068). Resolve this representation difference before treating the files as
a direct bus-by-bus parity pair. RAW/EPC load and shunt counts also differ from
MATPOWER's bus-level load representation; they are not directly equivalent
object counts.

### Follow-up work

1. Align RAW, EPC, and MATPOWER bus identities, including the expanded
   three-winding terminals, before comparing state values bus by bus.
2. Compare the three solved cases' P/Q injections, branch and transformer
   flows, switched-shunt states, and all nine DC transfers, including losses
   and converter reactive behavior.
3. Preserve the three-format power-flow results as regressions and verify that
   the EPC converter records and MATPOWER `dcline` rows remain active in the
   solved models.

The `.pwb` and `.pwd` files are present as references, but GridDyn does not
currently dispatch those extensions as input formats. Current static-run
follow-ups are also tracked in
[Power-flow validation follow-ups](powerflow-validation-followups.md).
