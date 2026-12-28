# Further external-case models and capabilities — December 23, 2026

Current working scope is now restricted to **DYR/DYD import and missing
dynamic names**; see [the focused priority list](dyr-dyd-next-models-2026-12.md).
GIC, SEQ, and native InterPSS import are outside the current priorities.
The broader findings below are retained as reference material.
The [six-model implementation guide](six-additional-dynamic-models.md)
records the current URST5T/EXDC1/GENTPF/MOTOR1/CIMTR2/CIM5BL support.

The further review of `C:\data\Documents\codeProjects\griddyn_test_cases`
found additional work beyond the existing DYR/DYD inventory: **BPA FJ/FK/FV
excitation models, geomagnetically induced current (GIC) studies, sequence
network studies, and external study/patch import**. It also found corpus
repair and validation work that should precede new model implementation.

The [December 14 review](test-case-coverage-refresh-2026-12.md) remains the
main model and power-flow worklist. This supplement extends its scope; it does
not supersede its model-specific limitations.

## Refreshed baseline and scope

The existing static inventory was rerun against current source:

```powershell
python scripts/audit_test_case_coverage.py `
  C:\data\Documents\codeProjects\griddyn_test_cases `
  --output output/test-case-coverage-2026-12-23
```

All 244 inventoried file/member paths and their SHA-256 hashes match the
previous `controllers-implemented` inventory. After the six-model implementation wave, current counts are:

| Format | Name-dispatched records | Missing dispatch | Missing names | Intentionally ignored |
| ------ | ----------------------: | ---------------: | ------------: | --------------------: |
| DYR    |                  12,277 |              555 |            23 |                     0 |
| DYD    |                     435 |               11 |             7 |                    94 |

These are in-service records in exact-content unique files. Name dispatch
does not establish parameter, default, equation, or trajectory compatibility.
The AESO v32/v33 dynamics exports are distinct files describing overlapping
machine populations: REXSYS still affects 51 machines and EX2000 23 machines
**per export**, not 102 and 46 different machines.

The supplemental inspection covered all 60 `.ipss` files, XML roots and
decoded InterPSS forms, all 14 ZIP member lists, all three RAR member lists,
selected RAR CSV contents, all five FMU descriptors, all four XLSX workbook
layouts, and selected SEQ/SWI/IDV/CON records. Additional format counts are:

| Material | Loose files | ZIP members | Exact-content unique files |
| -------- | ----------: | ----------: | -------------------------: |
| SEQ      |          40 |          43 |                         43 |
| IDV      |           5 |          11 |                         16 |
| SWI      |          13 |           0 |                         13 |
| CON      |           2 |           0 |                          2 |
| IPSS     |          60 |           0 |                         60 |
| IPSSDAT  |           4 |           0 |                          4 |
| XML      |          70 |           0 |                         69 |
| FMU      |           5 |           0 |                          5 |

The XML count includes six unpacked FMU descriptors. No new whole-case
power flows or external controller trajectories were validated. Binary
SAV/PWB/OUT data, legacy XLS workbook cells, and PDF paper contents were not
re-audited. SAV already has a current reader; this review makes no additional
binary-format coverage claim.

## Additional model and capability work

### BPA FJ, FK, and FV exciters

`interpss/ieee_odm/07c_2010_Mach_Exc0627.xml` contains eight
`excBPATypeFK`, six `excBPATypeFV`, and four `excBPATypeFJ` assignments.
`07c_2010_Mach_Exc0625.xml` has six FV and four FJ assignments; its eight
other assignments are `excIEEE1981ST1`. These are alternate exports, so their
counts should not be added as independent machines. The smaller
`interpss/ieee_odm/EQG007_OMIB.xml` contains one FJ assignment and is a useful
candidate for a focused fixture.

There is no dedicated BPA FJ/FK/FV model or BPA/ODM reader in current source.
The FJ example supplies `KA`, `TA`, regulator and field limits, `TB`, `TC`,
`KF`, `TF`, and `KC`; FK instead includes `VIMAX`/`VIMIN`. Obtain the exact
diagrams and saturation/rectifier rules before deciding whether an existing
exciter can reproduce each family. Similar parameter names alone are
insufficient grounds for aliases.

The paired BPA `.dat`/`.swi` files can help establish provenance. Existing
IEEE exciters and synchronous machines offer mapping candidates for the
other ODM models; those are initially importer/compatibility work, not
evidence that every model needs a new native implementation.

### GIC and geomagnetic voltage stability

`UIUC150/uiuc-150bus.xlsx` supplies a concrete additional study family:

- `Substations` includes coordinates and nonzero grounding resistance.
- `Transformers` includes winding connections, high/low coil resistance,
  and a `K` field whose exact meaning needs documentation.
- `GIC results (1 V per km East)` provides 60 transformer effective-current
  results. The 92–63 transformer has a reference value of 8.111 A per phase.
- `GIC ss voltage stability` provides reactive losses and bus voltages over
  an electric-field sweep. It reports 475.21 MVAr at 1 V/km and no convergence
  at 14 V/km.

No native GIC/geoelectric-network implementation was found in source or
current documentation. Supporting this requires a grounded DC network,
geoelectric line-voltage sources, winding/neutral connections, effective
transformer GIC, and documented coupling of GIC to AC reactive consumption.
`TxThermalModel` supplies ordinary transformer thermal behavior; it does not
provide this electrical mechanism.

This is a new capability with useful supplied benchmarks. Start by reproducing
the 1 V/km current results, then the reactive-loss and voltage sweep. Confirm
the reference conventions and missing DC resistance assumptions first.

### Sequence networks and short-circuit studies

There are 43 exact-content unique SEQ files across loose files and archives.
Their records include nonzero sequence impedances. InterPSS also supplies
`geditor/acsc/Acsc5Bus.ipss` and `xml/RunAcscCase.xml`, while ODM files contain
zero-sequence load/branch data and transformer grounding connections.

Current extension dispatch has no SEQ or InterPSS short-circuit reader. The
native transmission network does not supply the imported negative/zero
sequence networks and grounding semantics needed for those studies.
`ThreePhaseLoad`, FMI phase interfaces, and `ShuntTD` expose phase quantities
around a positive-sequence network; their existence does not establish a
sequence-network short-circuit solver.

This is a separate capability project. Preserve generator sequence impedances,
transformer vector groups and grounding, and mutual coupling; validate fault
currents and voltages against documented references. The inspected InterPSS
run file requests three-phase faults; broader unbalanced-fault validation
would need additional defined scenarios.

### AESO corrections and external event/contingency studies

`AESO_cases/PBCS2013_AuxiliaryData-ReportAndErrata_R15.zip` contains ten IDV
errata scripts. Despite some early comments saying "No Errata", later sections
contain active corrections. The 2015SL script, for example:

- patches generator source reactance and dispatch through sparse `RDCH` cards;
- purges the 88–90 T1/T2 branches and changes the Bickerdyke transformer
  representation to include tertiaries;
- changes WATL two-terminal DC/converter fields and a switched shunt;
- updates sequence transformer data and an impedance-correction table.

These are not additional dynamic model names. They are a missing case-update
workflow that can materially affect a reference comparison. Current input
dispatch has no IDV interpreter. Establish whether a chosen base export already
contains each correction before applying it; preserve blank-as-unchanged
fields, device identities, deletions, and command order.

`Run.IDV`, `interpss/psse/v30/Bus200/new1.idv`, both `.con` files, and root
`contingency.output.swi` supply additional fault, clearing, branch-trip,
channel, and contingency definitions. GridDyn has native events and relays,
but does not import these study languages. The root SWI uses a different
study syntax from the BPA SWI cards. A focused converter to native event
definitions is a useful first step; reproduce time units and circuit IDs,
and diagnose commands that cannot be represented.

## Import and corpus integrity findings

### InterPSS XML can appear to load without importing a network

The `.ipss` files have `ipss-1.0` or `jgx-1.0` roots and URL-encoded model
forms. Other XML files use InterPSS or IEEE ODM namespaces. GridDyn's XML
reader is not an importer for these schemas.

With a workspace copy of `EQG007_OMIB.xml`, the existing Debug executable
returned success while printing unrecognized `dstabnet` and other fields,
then `areas=0 buses=0 links=0 relays=0 gens=0 loads=0`. Current
`readElementFile.h` also sends a parsed root to the generic simulation reader
without an ODM-specific route.

Add explicit schema recognition/rejection or a real adapter. Coverage checks
must assert expected object populations; process exit status alone can mark
an unsupported case as passing. `.ipss` and `.ipssdat` also lack extension
routes. The 60 decoded IPSS files include Java CML controller scripts for
high-value selection, lookup, switching, and control blocks. Native blocks are
potential translation targets, but Java CML import/execution is additional
work. Disabled/default controller forms must not be counted as active models.

### Repair legacy cases before classifying their models

Among 33 files with a GridDyn root, 23 fail a strict XML parse because of
malformed syntax, commonly unquoted numeric attributes. A workspace copy of
`180busDynamicTest.xml` also fails in the existing executable with
`Error parsing element attribute`. Eight other files use undeclared prefixes
in colon-containing parameter tags; that is a strict XML portability finding,
not a demonstrated rejection by GridDyn's parser.

Several imports reference absent paths: the `griddyn-39bus-test*.xml` files
use an old `../IEEE_test_cases` layout; the coupled cases need generated
`output/...` networks; `cyme_test.xml` references an absent `ieee14.cdf`.
The root **`Ieee14Bus.xml` is an HTML "Error 404" page**, not a network case.
Two `sim3-griddyn-config` files still reference retired FSKIT communication.
Migrate that boundary to the supported HELICS interface as appropriate;
see [HELICS integration and FSKIT migration](../building.md#build-and-run-with-helics).

Do repairs on separate working copies, record the original source, and check
expected objects and resolved imports before attributing failures to missing
electrical models.

### FMU reference availability

Three OpenIPSL FMUs are FMI 2.0 Model Exchange with win64 binaries: TGOV1,
GENROE, and PSAT TGTypeIII. They are potential comparison sources, subject to
dependency and initialization checks; no FMU was instantiated in this review.

`DUMMY_0CYMDIST.fmu` is FMI 2.0 with only a win32 binary, so it cannot be loaded
into a 64-bit process. `Demo_testPSSE.fmu` is FMI 1.0 and also win32-only.
The current CMake target builds the FMI 2 importer; the old FMI 1 helper
source is not part of that target. Re-export/rebuild these references before
treating failures as missing native models. `fmus/configuration.json` also
contains absolute paths from an older workspace.

## Newly available references and remaining priorities

Windows `tar` can read all three RAR archives without extracting them:

```powershell
tar -tf C:\data\Documents\codeProjects\griddyn_test_cases\Glover7BusSystem1_Network.rar
tar -tf C:\data\Documents\codeProjects\griddyn_test_cases\Glover7BusSystem1_SolutionDetails.rar
tar -tf C:\data\Documents\codeProjects\griddyn_test_cases\Representative-GBNetwork.rar
```

Glover supplies eight network CSVs and ten solution CSV/TXT/MATLAB files,
including Ybus, the power-flow Jacobian, mismatches, and regulation results.
Its "Cost Curves Cubic" table has zero cubic coefficients in all five rows,
so it does not demonstrate an active cubic-cost gap. The GB archive supplies
an XLS workbook and five PDFs. These expand reference coverage without
establishing new electrical model requirements.

The Texas2000 and UIUC XLSX files also provide bus-voltage/angle reference
tables. Spreadsheet import requires format-specific conversion; generic CSV
support does not imply PowerWorld spreadsheet or exported-table compatibility.
`entsoe.zip` is geographic topology data without the impedances, load dispatch,
and other inputs needed for a complete electrical case. Treat it as network
construction data, not as a ready-to-solve benchmark.

The following was the broader review's initial suggested order. The
[focused DYR/DYD priority list](dyr-dyd-next-models-2026-12.md) now governs
the current work:

1. Repair/select runnable fixtures and detect foreign XML/empty imports.
   Resolve the AESO errata provenance before reference comparisons.
2. Continue the existing power-flow priorities: grouped remote RAW shunts,
   EPC remote generator regulation, RAW VSC active transfer, and older EPC
   DC/multiterminal converter coupling. Current source still contains the
   explicit grouped-shunt rejection, remote-regulation TODO, and VSC zero
   active-transfer equivalent.
3. Collect exact references for REXSYS/EX2000 and the additional BPA FJ/FK/FV
   families. Keep MOTOR1, GENCC, and GENTPF as distinct native-model work.
4. Add focused study/patch conversion and use the newly found solution tables
   for comparisons of existing models.
5. Scope GIC and sequence-network studies as separate capability projects.

Local evidence is under `output/test-case-coverage-2026-12-23`, including the
refreshed inventory, ODM/IPSS observations, corrected AESO patch observations,
workbook layouts, RAR/FMU inventories, and `probes/results.json`. The three
executable probes used the existing Debug binary, which reports
`0.13.0-main-g049b5625-dirty (2026-10-10)`; they are corroboration, not a fresh
build of today's source. The case corpus was not modified.
