# Test case import gap worklist

The current corpus assessment is the
[December coverage refresh](test-case-coverage-refresh-2026-12.md). It reports
573 DYR records without name dispatch, down from 816 before IEELBL, WSIEG1,
WEHGOV, and legacy ESAC8B were implemented. The older scan counts and smoke
runs in this worklist are historical evidence, not the current support matrix.
WSIEG1 includes DB2 backlash; WEHGOV includes settled zero-flow shutdown and
restart. Explicit DYD `def` profiles for these controllers and ESAC8B use
documented reference parameters with provenance warnings. Vendor defaults
and independent trajectories remain pending; see the
[model notes](wsieg1-wehgov-esac8b-models.md).

December 14, 2026 follow-up: IEELBL now reads the 14-parameter bus-load
characteristic through the existing IEEL factory. Bus templates override
IEELAL's all-load template independently of record order; fixed shunts and
controlled loads retain their behavior. See [reader and test notes](ieelbl-dyr-compatibility.md).
The earlier MOTOR1 model-only assessment was too broad: the corpus records
attach transient induction machines to negative-output generators. The native
one-state `motor1` load is not an exact implementation. See [the MOTOR1 schema
and integration assessment](motor1-dyd-assessment.md).

GridDyn reads 39 more generator-controller records in `Base.dyr` with native
implementations of IEET1A, EXAC1A, BBSEX1, and GAST2A.

- **IEET1A** reads 13 parameters. The field loop uses saturated exciter feedback
  for the rate washout. The field-output clamp is downstream of that loop.
  `EFDMAX` also supplies the voltage for the second saturation point.
  For zero `VRMAX` or `KE`, GridDyn uses its automatic DC-exciter initialization.
  The zero-ceiling record at bus 18274 yields ±5.18308 pu, matching the explicit
  ±5.1831 pu at buses 18275 and 18297 to DYR precision. With zero `KE`, initial
  regulator voltage is one tenth of the effective ceiling. These zero-value
  conventions still need confirmation against a PSS/E IEET1A trajectory.
  [DC-exciter initialization equations](type5-compound-exciters.md) and
  [PowerWorld diagram](https://www.powerworld.com/WebHelp/Content/TransientModels_HTML/Exciter%20IEET1A.htm)
- **EXAC1A** reads 17 parameters. The washout sees rectified `EFD` and the
  field integrator and OEL3C's exciter-current input see
  `VFE = VE * (KE + SE(VE)) + KD * XadIfd`. The PSS/E variant uses unity
  speed multiplication. GridDyn evaluates saturation on `VE` as drawn in
  PowerWorld and used in OPAL-RT initialization. The OPAL-RT runtime diagram
  connects the saturation input to rectified `EFD`.
  [PowerWorld diagram](https://www.powerworld.com/WebHelp/Content/TransientModels_HTML/Exciter%20EXAC1A.htm) and
  [OPAL-RT equations](https://github.com/Opal-RT-Technologies-public/ephasorsim-modelica-library/blob/073f454a4f0883a05b5f51e29a7a222f45a07d82/modelica/OpalRT/Electrical/Control/Excitation/EXAC1A.mo)
- **BBSEX1** reads 11 parameters. Its regulator lag uses the limited regulator
  voltage as feedback, and the field limits scale with machine terminal
  voltage. The switch places the supplemental signal at the input or output.
  Its stabilizing feedback export is zero because the diagram has no washout.
  [PowerWorld diagram](https://www.powerworld.com/WebHelp/Content/TransientModels_HTML/Exciter%20BBSEX1.htm)
- **GAST2A** reads 31 parameters. The speed governor supports droop and
  isochronous operation. The lower speed or temperature request drives fuel
  flow, and entering the hot region resets the temperature PI output to the
  speed request. The three transport delays use OPAL-RT's second-order Padé
  realization and bypass at zero delay. Mechanical power is converted from
  turbine MW rating to machine MVA base. The turbine torque uses the positive
  fuel-flow slope in OPAL-RT's `TurbineF2` equations.
  [OPAL-RT governor](https://github.com/Opal-RT-Technologies-public/ephasorsim-modelica-library/blob/073f454a4f0883a05b5f51e29a7a222f45a07d82/modelica/OpalRT/Electrical/Control/TurbineGovernor/GAST2A.mo)
  and [turbine and combustion blocks](https://github.com/Opal-RT-Technologies-public/ephasorsim-modelica-library/blob/073f454a4f0883a05b5f51e29a7a222f45a07d82/modelica/OpalRT/Electrical/Control/TurbineGovernor/Internal.mo)

GridDyn reads the seven-field `STAB1` and 18-field `TGOV3` records in `Base.dyr`.

- **STAB1** applies `K*s/(1+s*T)` to rotor speed deviation. The first DYR
  field is `K/T`, so a speed step of size `d` gives an initial washout
  output of `(K/T)*d` that decays with time constant `T`. Two lead-lag
  stages use the DYR ratios `T1/T3` and `T2/T4`, followed by symmetric
  clipping at `HLIM`.
  [PowerWorld diagram](https://www.powerworld.com/WebHelp/Content/TransientModels_HTML/Stabilizer%20STAB1.htm)
  and [OPAL-RT equations](https://github.com/Opal-RT-Technologies-public/ephasorsim-modelica-library/blob/073f454a4f0883a05b5f51e29a7a222f45a07d82/modelica/OpalRT/Electrical/Control/Stabilizer/STAB1.mo).
- **TGOV3** sums steam-bowl, reheater-outlet, and crossover flows using
  the supplied `K1`, `K2`, and `K3`. Its intercept valve uses OPAL-RT's
  fixed position-to-flow curve, which passes about 0.51% of reheater
  pressure at full closure. Set `fast_valve_time` in seconds to schedule
  a single operation. The default leaves the valve open. From the trigger,
  `TA` is time to full closure, `TB` is time to start reopening, and `TC`
  is time to full reopening. GridDyn requires positive `T3`, `T4`, `T5`,
  and `T6` and bypasses the speed filter when both `T1` and `T2` are zero.
  [OPAL-RT governor](https://github.com/Opal-RT-Technologies-public/ephasorsim-modelica-library/blob/073f454a4f0883a05b5f51e29a7a222f45a07d82/modelica/OpalRT/Electrical/Control/TurbineGovernor/TGOV3.mo)
  and [intercept-valve curve](https://github.com/Opal-RT-Technologies-public/ephasorsim-modelica-library/blob/073f454a4f0883a05b5f51e29a7a222f45a07d82/modelica/OpalRT/Electrical/Control/TurbineGovernor/Common/FlowValvePosition.mo).

December 2026 follow-up: IEEET5, IEET5A, IEEEX3, EXST2, and EXST2A now have
native diagram-based equations and strict DYR/compact DYD paths. All 61
Base.dyr parameter sets have individual reader coverage. See the
[equation choices and validation limits](type5-compound-exciters.md).

December 2026 update: IEEET4, IEEEX4, EXDC4, ST5B and ESST5B now have
native models and strict DYR/compact DYD paths. The 65 Type 4 corpus
parameter sets have reader coverage. Parameter-free ST5B/ESST5B DYD records
use OpenIPSL defaults with an explicit compatibility warning. See
[equations, schemas and validation limits](rheostat-st5b-models.md).

November 2026 update: PSS/E `IEEEG3`, `WPIDHY`, and `MNLEX2` now have
native DYR paths. IEEEG3 uses a dedicated linear hydraulic turbine rather
than HYGOV4. MNLEX2 also routes through EXST1, EXAC1, and ESST1A (UEL=1).
WPIDHY rejects the two unordered zero-intermediate-point curves at Base.dyr
bus 82160, IDs 1/2. The inventory counts below are historical; implementation
scope and pending external validation are in the
[model notes](ieeeg3-wpidhy-mnlex2-models.md).

This document tracks import/model coverage gaps found by scanning the external
GridDyn test-case corpus at:

```text
C:\data\Documents\codeProjects\griddyn_test_cases
```

Note: the initially requested path
`C:\data\Documents\codeProjects\griddyn\_test\_cases` was not present on the
local machine used for this scan.

The intent is planning: each item lists the work to do, the code area likely to
change, and the corpus files that exercise the gap. Unless otherwise noted,
paths under "Exercised by" are relative to the case corpus root above.

Last audit basis: static parser/source scan, Release component tests, current
DYR dispatch/source review, and ACTIVSg10k dynamic smoke runs through
2026-09-29.

Current model update (2026-10-22):

- `PSS2B` and `ESAC2A` now have native OpenIPSL-based equations, DYR and
  explicit positional DYD import, analytic Jacobians, partitioned equation
  checks, and limiter/step regressions. PSS2B supports only a local signal
  subset: modes 1/2 share machine speed, mode 4 is mechanical-power deviation,
  and remote `BUSR`/mode 6 are rejected. ESAC2A's optional UEL/OEL inputs are
  absolute selector levels, not additive actions. See [model notes](pss2b-esac2a-models.md).
- Existing `ESST2A` now has documented OEL summation, optional absolute UEL,
  TR/TA bypasses, stricter reader validation, and coupled partitioned/limiter
  regressions. It retains GridDyn's compact 13-value record schema; general
  PSLF selector/trailer and `def` records remain unsupported. See
  [ESST2A notes](esst2a-model.md).
- Historical unsupported counts below remain the earlier inventory.
  ESAC2A implementation is complete for the documented core; remaining work
  is corpus-specific record variants and independent external trajectories.
  ESAC2A and ESST2A use GridDyn's bounded integrators, so external
  limit-transition parity remains open. No new whole-corpus scan is implied.

Resolved during this audit:

- PSS/E `GENROE` and `IEEEX1` are no longer unsupported DYR records. Native
  models, exact field mappings, initialization/residual/Jacobian checks, and
  reader/component tests are now present. The historical corpus counts below
  remain the pre-integration scan; representative whole-case and independent
  external-trajectory validation are still follow-up work.
- RAW generator step-up transformer import no longer belongs on the active
  worklist. It was isolated from
  `interpss\psse\v30\42bus_3winding_from_PSSE_V30.raw` to the fifth generator
  record, at bus 301, whose nonzero `RT/XT` creates an internal step-up
  transformer bus/link. The reader used `gen->find("bus")` instead of the
  generator's actual parent bus, which could resolve to the static default bus;
  adding the internal step-up bus through that default bus failed with the
  generic `failure to add object`. The move also now keeps a temporary owning
  reference while reparenting the generator. A regression fixture was added as
  `test\test_files\input_tests\raw_generator_step_up.raw`.
- RAW v30 transformer `maxtap` import no longer belongs on the active worklist.
  `interpss\psse\v30\42bus_3winding_from_PSSE_V30.raw` and the `NoDC` variant
  contain `COD=4` transformer records. The reader created a fixed `AcLine` for
  those unsupported control codes, but then still applied adjustable-transformer
  fields such as `maxtap`. The parser now applies those fields only when the
  created object is an `AdjustableTransformer`; unsupported control codes are
  imported as fixed transformers with a warning. A regression fixture was added
  as `test\test_files\input_tests\raw_transformer_cod4_fixed.raw`.
- The 42-bus RAW v30 power-flow failure is resolved. Its independent causes
  were reversed receiving-end DC-link power, VSC `MODE=2` terminals being
  treated as voltage controllers, and stale aggregate Q limits when generators
  behind explicit step-up impedances registered after their controlled bus.
  The normal power-flow path now converges with 103 states, 49 buses, and 63
  links. Portable regressions cover DC transfer direction, VSC terminal modes,
  and late remote-generator Q-limit aggregation.
- The merged ACTIVSg10k dynamic compatibility work no longer stops at the
  EXAC1 `TA=0` or valid GENSAL `Xdp == Xdpp` cases. EXAC1/EXAC2 limiter root
  transitions also have stale-direction and rearm regression coverage. A
  Release RAW/DYR smoke run reaches `t=1.03 s` after a 10 MW load step, but
  full 10-second trajectory validation and the resulting root-cascade
  performance work remain open.
- The historical unsupported-model scan is pre-integration evidence for
  several source-backed records. Current reader/model paths now exist for
  `GENSAE`, `IEEET2`, `IEEET3`, `ESST1A`, `AC8B`, and `ESAC5A`; retain them as
  validation work, not missing implementation work. `IEEET2` now has the
  exact 14-field PSS/E/OpenIPSL mapping, native factory alias, initialization,
  residual, and analytic-Jacobian coverage.
- The renewable chain is no longer a planned-from-scratch gap: `REGCA1`,
  `REECA1`, `REECB1`, `REPCA1`, and the current WECC wind components have
  native models and reader paths. Remaining work is case-level and external
  trajectory validation plus the separate `WT3*` implementation.

## Loader / extension dispatch gaps

Relevant source: `src/fileInput/fileInput.cpp`.

### [ ] FILE-001: Implement or explicitly reject UCT input

- Current behavior: `.uct` has a dispatch branch but no implementation, so UCT
  files load as an empty system.
- Format review:
  - The `.uct` files do not match any existing reader format.
  - They use UCTE/UCT-style section markers such as `##C`, `##BaseVoltage`,
    `##N`, `##Z*`, `##L`, `##T`, `##R`, and `##TT`.
  - This does not match:
    - CDF/IEEE: `BUS DATA FOLLOWS`, `BRANCH DATA FOLLOWS`, `-999`
      terminators.
    - RAW/PSS/E: comma-separated record sections with `0 / END ... BEGIN ...`
      markers.
    - EPC: lowercase `bus data [n]`, `branch data [n]`, etc.
    - PSP: numeric section code cards such as `1`, `4`, `5`, `15`.
- Work needed:
  - Either implement `loadUct` and wire it into `loadFile`, or emit a clear
    unsupported-format diagnostic instead of silently producing an empty model.
- Exercised by:
  - `interpss\ucte\AusPower_TestCase_Xfr.uct`
  - `interpss\ucte\IEEE14.uct`
  - `interpss\ucte\MarioTest1_Simple.uct`
  - `interpss\ucte\MarioTest2_Xfr.uct`
  - `interpss\ucte\MarioTest3_XfrReg.uct`
  - `interpss\ucte\MarioTest4_PSXfr1.uct`
- Smoke result:
  - `IEEE14.uct` loaded with `0 buses=0 links=0 gens=0 loads=0`.

### [ ] FILE-002: Recognize `.ieee` as IEEE CDF, or require extension override

- Current behavior: CDF is reached through `.cdf` and `.txt`; `.ieee` files are
  not mapped and currently load as empty systems.
- Format review:
  - Most `.ieee` files in `interpss\ieee_format` are directly CDF-shaped and
    match the current fixed-column CDF reader:
    - first card contains the system base MVA in the CDF location,
    - bus section begins with `BUS DATA FOLLOWS`,
    - branch section begins with `BRANCH DATA FOLLOWS`,
    - sections terminate with `-999`.
  - The `UCTE_2000_*.ieee` files are confusingly named but also appear
    CDF-shaped, not UCT-shaped.
  - `ieee14_comma.ieee` has CDF section markers, but the data rows are
    comma-delimited. That does not match the current CDF reader's fixed-column
    substring parsing. A direct extension mapping would help the normal
    fixed-column `.ieee` files but not the comma-delimited variant.
- Work needed:
  - Map fixed-column `.ieee` files to the CDF reader if that is intended.
  - Add CDF validation/detection so comma-delimited CDF variants can be rejected
    cleanly or normalized before parsing.
  - Alternatively add a diagnostic that instructs users to rename/override
    compatible fixed-column `.ieee` files as `.cdf`/`.txt`.
- Exercised by:
  - `interpss\ieee_format\ieee14.ieee`
  - `interpss\ieee_format\ieee14_comma.ieee`
  - `interpss\ieee_format\Ieee14Bus.ieee`
  - `interpss\ieee_format\ieee30.ieee`
  - `interpss\ieee_format\ieee57.ieee`
  - `interpss\ieee_format\ieee118.ieee`
  - `interpss\ieee_format\ieee300.ieee`
  - `interpss\ieee_format\UCTE_2000_Summer.ieee`
  - `interpss\ieee_format\UCTE_2000_WinterOffPeak.ieee`
  - `interpss\ieee_format\UCTE_2000_WinterPeak.ieee`
- Smoke result:
  - `ieee14.ieee` loaded with `0 buses=0 links=0 gens=0 loads=0`.
  - `interpss\ieee_format\ieee300Bus.txt` did load as a CDF-style case.
- Compatible with existing reader:
  - Yes for fixed-column `.ieee` files, if routed to `loadCdf`.
  - No for `ieee14_comma.ieee` without comma normalization or a separate
    delimited-CDF path.

### [ ] FILE-003: Avoid treating arbitrary `.txt` tables/reports as CDF cases

- Current behavior: all `.txt` files route to the CDF reader.
- Work needed:
  - Add CDF header validation before parsing, or improve diagnostics when a
    `.txt` file is not CDF.
- Exercised by:
  - `RTS96\branch_data.txt`
  - `RTS96\bus_data.txt`
  - `RTS96\gen_param.txt`
  - `RTS96\dc_line_data.txt`
  - `interpss\psse\PSSE_5bus_output.TXT`
  - `interpss\ipssdata\A.txt`
  - `interpss\ipssdata\B.txt`
- Smoke result:
  - `RTS96\branch_data.txt` aborts with `unable to convert string`.

### [x] FILE-004: Add basic PSLF `.dyd` dynamic-data support

- Current behavior: `.dyd` is dispatched through its own reader and attaches
  records whose schemas map directly to existing DYR model loaders. Unsupported
  model families are summarized and reported as an import error.
- Read the static `.save`, `.epc`, `.raw`, `.m`, or `.py` network before its
  `.dyd` or `.dyr` models. Both dynamic readers warn when the network has no
  buses yet. Load templates apply to the existing loads when their records are
  read. If several dynamic files set a characteristic on the same load, later
  files replace earlier ones; scope precedence is resolved within each file.
- Deliberate compatibility boundary:
  - `WLWSCC`, `ALWSCC`, `ZLWSCC`, and `BLWSCC` select system, area, zone, and
    bus scopes, respectively. More specific scopes override broader ones in
    that order, independent of the order of records in the DYD file.
  - Exact ZIP and frequency-dependent cases use those existing load models;
    other parameter sets use the dedicated WSCC load.
  - Fixed shunts and controlled load devices such as switched shunts retain
    their static-network behavior when scoped load characteristics are applied.
  - `BLWSCC` is bus-scoped in DYD files, including when PowerWorld writes it
    for a model assigned to a particular load. If a bus has multiple loads,
    the DYD record cannot distinguish them and is applied to the bus loads.
- Work remaining:
  - Extend the direct-model mapping as additional DYD model families are
    implemented.
- Exercised by:
  - `39busCase\IEEE 39 bus.dyd`
  - `3mach-inf_bus\PSLF\ThreeMIB_Benchmark_System.dyd`
  - `Austrailian14bus\LF_Case01_R4_S\AU14GenModel.dyd`
  - `Austrailian14bus\LF_Case02_R4_S\AU14GenModel.dyd`
  - `Austrailian14bus\LF_Case03_R4_S\AU14GenModel.dyd`
  - `Austrailian14bus\LF_Case04_R4_S\AU14GenModel.dyd`
  - `Austrailian14bus\LF_Case05_R4_S\AU14GenModel.dyd`
  - `Austrailian14bus\LF_Case06_R4_S\AU14GenModel.dyd`
  - `illinois200\Illinois200_dynamics.dyd`
  - `pslf\2tdc.dyd`
  - `pslf\motor.dyd`
  - `pslf\mtdc-PDCI.dyd`
  - `pslf\t3ps.dyd`
  - `pslf\t3ps1.dyd`
  - `pslf\test21exc-V161.dyd`
  - `pslf\upfc.dyd`
  - `TwoAreaSystem\1.Benchmark_4ger_ESST1A_TGR_2015\Benchmark_4ger_33_2015.dyd`
  - `TwoAreaSystem\2.Benchmark_4ger_ESST1A_noTGR_PSSmod_2015\Benchmark_4ger_33_2015.dyd`
  - `TwoAreaSystem\3.Benchmark_4ger_ESST1A_noTGR_PSSori_2015\Benchmark_4ger_33_2015.dyd`
- Models observed in `.dyd` files:
  - `ieeest` 102, `genrou` 87, `tgov1` 52, `gencls` 22,
    `vmetr` 18, `esac1a` 18, `gensal` 17, `exst1` 15,
    `wlwscc` 14, `exac1` 7, `hygov` 5, `fmetr` 5,
    `motor1` 4, `blwscc` 4, `exdc1` 4, `gencc` 4,
    `gast` 3, `scrx` 3, `gentpf` 2, `ieeeg1` 2,
    `dcmt` 2, plus one each of `sexs`, `esdc2a`, `epcmod`,
    `exeli2`, `esst7b`, `dc2t`, `esac3a`, `expic1`,
    `esst5b`, `esac7b`, `esst6b`, `esdc1a`, `esac2a`,
    `upfc`, `esdc3a`.

### [ ] DYD-001: Handle extended PSLF HYGOV parameters

- Current behavior: the DYD adapter passes the 12-field PSS/E-compatible
  HYGOV prefix to the existing DYR loader and discards the remaining fields.
  This lets extended records load but does not preserve the extension's model
  behavior.
- The ACTIVSg500 record in
  `test\test_files\texas_am\ACTIVSg500\ACTIVSg500_dynamics.dyd` has the
  extended suffix: `ttrip` (called `Ttur` in PowerWorld documentation), `tn`,
  `tnp`, `db1`, `eps`, `db2`, six `(GV, Pgv)` curve points, `hdam`, six `Bgv`
  blade-servo points, `bmax`, and `tblade`. In this record, `ttrip` is `0.5`,
  `hdam` is `1`, and `tblade` is `100`.
- These fields are documented for PSLF HYGOV as well as by PowerWorld; they are
  not arbitrary trailing padding. See [PSERC report, Table A.1](https://documents.pserc.wisc.edu/documents/publications/reports/2019_reports/S_75_Final_Report.pdf#page=70)
  and [PowerWorld HYGOV parameter reference](https://www.powerworld.com/WebHelp/Content/TransientModels_HTML/Governor%20HYGOV%20and%20HYGOVD.htm).
- Work needed:
  - Define the supported source schema/version and parse the extension fields
    explicitly.
  - Implement the supported options; otherwise report unsupported active
    extension values instead of silently discarding them.
  - Add import and dynamic-behavior tests with nonzero extension values.
- Exercised by: `test\test_files\texas_am\ACTIVSg500\ACTIVSg500_dynamics.dyd`
  (HYGOV at bus 71).

### [ ] DYD-002: Handle PSLF IEEEST input delay

- Current behavior: the DYD adapter passes the 19 PSS/E-compatible IEEEST
  parameters to the existing DYR loader and does not model the trailing PSLF
  `Tdelay` parameter. Nonzero or invalid `Tdelay` values now produce a warning
  with the count and first source record location; zero values remain quiet.
  The ACTIVSg500 records for buses 144 and 145 set `Tdelay=0`, so ignoring the
  parameter does not change those records' delay behavior.
- PowerWorld's model reference identifies `Tdelay` as the final IEEEST parameter
  and notes PSLF support for the time delay. See [PowerWorld IEEEST reference](https://www.powerworld.com/WebHelp/Content/TransientModels_HTML/Stabilizer%20IEEEST.htm)
  and the [PSLF-supported model diagram](https://www.powerworld.com/files/Block-Diagrams-17.pdf).
- Work needed:
  - Implement the transport delay in the stabilizer using delayed-signal history;
    do not substitute a first-order lag.
  - Confirm the PSLF version/schema and add import and delayed-signal behavior
    tests when delay support is implemented.
- Exercised by: `test\test_files\texas_am\ACTIVSg500\ACTIVSg500_dynamics.dyd`
  (IEEEST at buses 144 and 145).

### [ ] DYD-003: Handle PSLF ESAC1A speed multiplier

- Current behavior: the DYD adapter maps the 19 PSS/E-compatible fields to
  ESAC1A and warns when the trailing PSLF `Spdmlt` is nonzero or invalid.
  The output scaling by generator speed is not implemented.
- Work needed: implement the speed-dependent Efd scaling and add a disturbed
  trajectory with nonzero `Spdmlt`.

### [ ] FILE-005: Add diagnostics for unsupported binary/container formats

- Current behavior: these files are present in the corpus but are not mapped by
  the loader. Some are expected to be unsupported, but the failure mode should be
  explicit.
- Work needed:
  - Decide policy: unsupported diagnostic, conversion guidance, or native
    support.
- Exercised by:
  - `.save` PSS/E binary saves: 18 files.
  - `.pwb` / `.pwd` PowerWorld files: 22 each.
  - `.xlsx`: 4 files.
  - `.zip`: 14 files.
  - `.rar`: 3 files.

PowerWorld `.aux` files now have a static network reader. Its supported
power-flow objects and current limits are described in the
[AUX reader guide](powerworld-aux-reader.md).

## DYR parser and dynamic model gaps

Relevant sources:

- `src/fileInput/gridDynReadDYR.cpp`
- `src/griddyn/exciters/*`
- `src/griddyn/governors/*`
- `src/griddyn/genmodels/*`

The DYR reader dispatches a fixed set of exact quoted model names. Unsupported
names are collected by model family and fail the import after the file is
scanned. The diagnostic includes each model count plus the first record's DYR
filename, line, bus, and machine ID rather than allowing a partial dynamic case
to continue silently.

### [ ] DYR-003: Add unsupported DYR model coverage

- Current behavior:
  - Unsupported model records are collected while the file is scanned.
  - The final error reports every unsupported model family and its count, with
    the first source record identified for triage.
- Work needed:
  - Add model loaders/classes, or create deliberate compatibility aliases where
    the model is equivalent to a supported implementation.
  - For batch inventory, the strict reader now provides the model-family
    summary directly; normal case loading remains intentionally strict.
- Historical highest-count families from the pre-integration scan; the status
  updates below describe current support:

| Count | Model    |
| ----: | -------- |
|   229 | `DISTR1` |
|   109 | `IEELBL` |
|    66 | `COMP`   |
|    59 | `EXAC3`  |
|    46 | `EXST3`  |
|    43 | `IEEEG3` |
|    35 | `IEEEX4` |
|    35 | `CSVGN1` |
|    34 | `IEEEX2` |
|    31 | `TIOCR1` |
|    31 | `CGEN1`  |

- Other families observed in the pre-integration scan:
  - `IEEET4`, `IEEET5`, `GAST2A`, `CRCMGV`, `WPIDHY`,
    `STAB1`, `EXST2`, `TGOV3`, `OEX12T`,
    `ESAC2A`, `IEET1A`, `IEET5A`, `MNLEX2`,
    `IEELAL`, `IEEEX3`, `WESGOV`, `ESAC3A`, `TGOV2`,
    `PTIST3`, `EXAC1A`, `IEEX2A`, `PTIST1`, `BBSEX1`,
    `EXST2A`, `USRMDL`, `HYGOV2`, `SYSANG`.
- Reference-source triage:
  - Local open-source references checked:
    - `C:\data\Documents\codeProjects\OpenIPSL`
    - `C:\data\Documents\codeProjects\PowerDynamics.jl`
    - `C:\data\Documents\codeProjects\ANDES`
    - `C:\data\Documents\codeProjects\GridKit`
  - GridKit has useful adjacent conventional-model references, but no exact
    source was found for this specific unsupported batch beyond adjacent models
    such as `GENROU`, `GENSAL`, `GASTPTI`, `HYGOV`, `TGOV1`, `IEEET1`,
    `EXAC1`, `EXAC2`, `ESDC2A`, `SCRX`, `EXPIC1`, `PSS1A`, `REGCA`,
    `REECB`, and `REPCA`.

Distribution-oriented records such as `DISTR1` remain inventory-only and are
excluded from the active implementation waves. The current queue is limited to
transmission-side positive-sequence models and their validation.

Status update (2026-10): `CSVGN1` now has a native `GenModelCSVGN1` implementation and PSS/E DYR mapping; its remaining model-validation work is an external PSS/E trajectory and case-specific voltage-signal confirmation. `GENTPJ`, `CIM5`, and `CIM6` have moved from the first implementation wave to the validation queue. `GENTPJ` has native equations and a PSS/E DYR reader; CIM5/6 have native saturation and torque equations but intentionally do not yet accept motor DYR records. Their remaining work is independent OpenIPSL trajectories plus Type-A/Type-B and single-/double-cage case variants.

Status update (2026-10-06): `IEEEG2`, `IEEEVC`, `IEE2ST`, `PSS2A`, and `STAB3` now have native GridDyn models, factory registration, DYR/DYD readers, initialization, analytic-Jacobian tests, and dynamic-generator integration. The remaining work is external trajectory/case validation; IEEEVC uses the compensated terminal-voltage output convention expected by GridDyn exciters, while the new stabilizers currently require local measurement modes.

Status update (2026-10-30): `STAB2A` now has native equations, factory registration, DYR and compact DYD mappings, initialization, analytic-Jacobian tests, and DAE/partitioned generator-exciter coverage. Its remaining work is an independent OpenIPSL trajectory; see [STAB2A model notes](stab2a-model.md).

Status update (2026-11-25): `COMP` now has strict DYR and compact DYD mappings
to the existing native `VoltageCompensatorIeeeVC`. The
[PowerWorld COMP reference](https://www.powerworld.com/WebHelp/Content/TransientModels_HTML/Voltage%20Compensator%20COMP.htm)
defines the single parameter `Xe` and the algebraic equation
`Vc = Abs(Vt - j*Xe*It)`. All 66 `Base.dyr` records have the form
`BUS 'COMP' ID Xe /`: 37 positive values, 28 negative, and one zero.
GridDyn's existing `VoltageCompensatorIeeeVC` evaluates
`Abs(Vt + (Rc + j*Xc)*It)`, so the equations agree with `Rc=0` and `Xc=-Xe`
under the same voltage/current convention. OpenIPSL has the adjacent IEEEVC
equation, rather than an exact COMP class. Reader regressions cover strict
field validation, both parameter signs, zero compensation, nondefault machine
ratings, initial exciter reference adjustment, and coupled Jacobians. The
PSS/E parameter-base convention still needs independent authoritative
confirmation; external simulator comparisons remain pending. See
[COMP mapping notes](comp-model.md).

Status update: IEEEX2, IEEX2A, EXAC3, ESAC3A, and EXST3 now have native
models, strict DYR mappings, and explicit compact DYD schemas. The 148
corresponding Base.dyr parameter sets are preserved in a portable reader
fixture, including two reversed AC3 saturation-point pairs. See
[legacy exciter equations and validation](legacy-exciter-models.md). General
PSLF default/trailer variants and independent simulator trajectories remain
validation work.

| Planning group                              | Models                                                                                                                            | Source position                                                                                                                                                                                                             | Suggested action                                                                                                                   |
| ------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------- |
| Implemented compatibility mapping           | `COMP`                                                                                                                            | DYR and compact DYD import into IEEEVC with `Rc=0`, `Xc=-Xe`; signed compensation and coupled regression coverage are present.                                                                                              | Confirm the external parameter-base convention and capture independent simulator trajectories; see [mapping notes](comp-model.md). |
| Validation wave: source-backed              | `GENSAE`, `IEEET2`, `IEEET3`, `ESST1A`, `AC8B`, `ESAC5A`, `GENTPJ`, `CIM5/6`, `CSVGN1`, `STAB2A`, `PSS2B`, `ESAC2A`, and `ESST2A` | Existing native paths are implemented and move to external validation.                                                                                                                                                      | Capture independent trajectories, then audit case variants and remaining signal-path assumptions.                                  |
| Implemented hydro/UEL wave                  | `IEEEG3`, `MNLEX2`, `WPIDHY`                                                                                                      | Native DYR mappings, dedicated hydro equations, and corpus exciter UEL routes are present. Two WPIDHY curve variants remain rejected.                                                                                       | Capture independent trajectories and resolve the zero-breakpoint convention; see [model notes](ieeeg3-wpidhy-mnlex2-models.md).    |
| Constrained compatibility path              | `TIOCR1`                                                                                                                          | The observed 29-parameter Bus200 transformer form is imported into `TimeOverCurrentRelay`; complete PSS/E/InterPSS field semantics remain unresolved.                                                                       | Keep the importer guarded to the observed variant and validate against an authoritative relay trajectory before broadening it.     |
| Implemented legacy exciter wave             | IEEEX2, IEEX2A, EXAC3, ESAC3A, EXST3                                                                                              | Native source-backed models and strict DYR/compact DYD mappings cover 148 corpus parameter sets; variant-specific feedback, limits, bypasses, and solver integration are tested.                                            | Capture independent trajectories and audit vendor default/trailer layouts; see [model notes](legacy-exciter-models.md).            |
| Implemented rheostat/ST5B wave              | IEEET4, IEEEX4, EXDC4, ST5B, ESST5B                                                                                               | Native equations, strict DYR/compact DYD mappings, all 65 Type 4 corpus parameter sets, limiter roots, bypasses and solver tests. Parameter-free ST5B/ESST5B DYD records use OpenIPSL defaults with an explicit diagnostic. | Capture independent trajectories and verify vendor defaults; see [model notes](rheostat-st5b-models.md).                           |
| Implemented IEEL load templates             | `IEELAL`, `IEELBL`                                                                                                                | Existing IEEL factory and 14-field records; bus scope overrides all-load scope independently of record order.                                                                                                               | Retain scope, voltage/frequency response and load-identity regressions; see [IEELBL notes](ieelbl-dyr-compatibility.md).           |
| Implemented AESO controller wave            | `WSIEG1`, `WEHGOV`, `ESAC8B`                                                                                                      | Separate native models, exact positional lists, backlash/settled closure, and warned DYD reference-default profiles.                                                                                                        | Capture independent vendor trajectories and confirm version-specific defaults; see [model notes](wsieg1-wehgov-esac8b-models.md).  |
| Archaeology / external documentation needed | `DISTR1`, `CGEN1`, `CRCMGV`, `OEX12T`, `WESGOV`, `TGOV2`, `PTIST3`, `PTIST1`, `HYGOV2`, `SYSANG`                                  | No exact local OpenIPSL/GridKit/PowerDynamics/ANDES source found. Several `interpss\psse\v30\Bus200` records look like protection, distribution, or legacy relay/control data rather than ordinary generator controls.      | Obtain PSS/E/InterPSS/vendor documentation, or choose explicit unsupported diagnostics/approved approximations.                    |
| Blocked external dependency                 | `USRMDL`                                                                                                                          | User-written model; DYR parameters alone are insufficient.                                                                                                                                                                  | Obtain compiled-model equations/source or an approved replacement before implementation.                                           |

- Exact source hits:

| Model    | Source found                        | Notes                                                                                                                                                                                                                                                 |
| -------- | ----------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `GENROE` | OpenIPSL + PowerDynamics.jl         | **Implemented; external trajectory pending.** Dedicated exponential saturation; do not alias to quadratic-saturation `GENROU`.                                                                                                                        |
| `GENSAE` | OpenIPSL + PowerDynamics.jl         | PowerDynamics has OpenIPSL validation tests; do not alias to quadratic-saturation `GENSAL`.                                                                                                                                                           |
| `ESST1A` | OpenIPSL + PowerDynamics.jl + ANDES | **Implemented; external trajectory pending.** Native model and DYR path exist; retain the source-specific limiter and signal-path audit.                                                                                                              |
| `IEEEX1` | OpenIPSL + ANDES                    | **Implemented; external trajectory pending.** Formerly the highest-count source-backed gap.                                                                                                                                                           |
| `IEEET2` | OpenIPSL                            | **Implemented; external trajectory pending.** Exact 14-field OpenIPSL/PSS/E order is mapped by the native DYR reader; validate the trajectory and case variants.                                                                                      |
| `IEEET3` | ANDES                               | Exact ANDES implementation exists.                                                                                                                                                                                                                    |
| `IEEEG2` | OpenIPSL                            | **Implemented; external trajectory pending.** Native governor equations, factory registration, DYR/DYD mapping, initialization, and analytic-Jacobian coverage are present.                                                                           |
| `IEEEVC` | OpenIPSL + ANDES                    | **Implemented; external trajectory pending.** Native terminal-current compensation is integrated into the dynamic-generator exciter path with DYR/DYD mapping and analytic-Jacobian coverage.                                                         |
| `IEE2ST` | OpenIPSL                            | **Implemented; external trajectory pending.** Native dual-input stabilizer, local signal modes, DYR/DYD mapping, and Jacobian coverage are present; remote routing remains open.                                                                      |
| `PSS2A`  | OpenIPSL                            | **Implemented; external trajectory pending.** Native dual-branch/ramp-tracking stabilizer, local signal modes, DYR/DYD mapping, and Jacobian coverage are present; remote routing remains open.                                                       |
| `STAB2A` | OpenIPSL                            | **Implemented; external trajectory pending.** Native ASEA power-sensitive stabilizer, DYR/compact DYD mapping, exact zero-time branches, and DAE/partitioned checks are present. See [model notes](stab2a-model.md).                                  |
| `STAB3`  | OpenIPSL                            | **Implemented; external trajectory pending.** Native power-sensitive stabilizer, DYR/DYD mapping, and Jacobian coverage are present; independent sign/scaling validation remains.                                                                     |
| `MNLEX2` | OpenIPSL                            | **Implemented; external trajectory pending.** Seven-field DYR import, existing native circular limiter, and additive UEL routes for corpus exciter pairings.                                                                                          |
| `WPIDHY` | OpenIPSL                            | **Implemented with curve restriction; external trajectory pending.** Dedicated eight-state PID hydro model and exact 21-field DYR mapping.                                                                                                            |
| `ESAC2A` | OpenIPSL                            | **Implemented; external trajectory pending.** Native equations, DYR/explicit DYD, and coupled partitioned checks exist; absolute selectors and general PSLF record variants have the restrictions described in [model notes](pss2b-esac2a-models.md). |
| `ESAC5A` | ANDES                               | **Implemented; external trajectory pending.** Native model and DYR path exist.                                                                                                                                                                        |
| `CSVGN1` | PowerWorld block diagram; PSS/E DYR | **Implemented; external trajectory pending.** Three-state controlled-susceptance model and machine-record DYR mapping exist; equation realization and current assumptions are documented in `csvgn1-model.md`.                                        |
| `IEEEX2` | Dynawo                              | **Implemented; external trajectory pending.** Native equations, strict DYR/compact DYD schemas, initialization, analytic derivatives, and coupled solver checks; see [model notes](legacy-exciter-models.md).                                         |
| `IEEX2A` | Dynawo                              | **Implemented; external trajectory pending.** Native equations, strict DYR/compact DYD schemas, initialization, analytic derivatives, and coupled solver checks; see [model notes](legacy-exciter-models.md).                                         |
| `EXAC3`  | PowerWorld block diagram            | **Implemented; external trajectory pending.** Native equations, strict DYR/compact DYD schemas, initialization, analytic derivatives, and coupled solver checks; see [model notes](legacy-exciter-models.md).                                         |
| `ESAC3A` | PowerWorld block diagram            | **Implemented; external trajectory pending.** Native equations, strict DYR/compact DYD schemas, initialization, analytic derivatives, and coupled solver checks; see [model notes](legacy-exciter-models.md).                                         |
| `EXST3`  | PowerWorld block diagram            | **Implemented; external trajectory pending.** Native equations, strict DYR/compact DYD schemas, initialization, analytic derivatives, and coupled solver checks; see [model notes](legacy-exciter-models.md).                                         |

- Exercised by:

The unsupported counts and model lists below are a pre-integration inventory snapshot. In
particular, the Australian DYR rows record that CSVGN1 was unsupported when the inventory was
captured; they are not a statement of current loader support.

| File                                                                                 | Pre-integration unsupported count | Main unsupported models                                                                   |
| ------------------------------------------------------------------------------------ | --------------------------------: | ----------------------------------------------------------------------------------------- |
| `Base.dyr`                                                                           |                              1599 | Pre-integration scan: `IEEEX1`, `IEEET2`, `COMP`, `EXAC3`, `IEEET3`, `EXST3`, many others |
| `interpss\psse\v30\Bus200\200bus-gen-0805.dyr`                                       |                               450 | `DISTR1`, `IEELBL`, `CGEN1`, `TIOCR1`, `OEX12T`                                           |
| `Austrailian14bus\LF_Case01_R4_S\AU14GenModel.dyr`                                   |                                29 | `GENROE`, `ESST1A`, `CSVGN1`, `IEELAL`                                                    |
| `Austrailian14bus\LF_Case02_R4_S\AU14GenModel.dyr`                                   |                                29 | `GENROE`, `ESST1A`, `CSVGN1`, `IEELAL`                                                    |
| `Austrailian14bus\LF_Case03_R4_S\AU14GenModel.dyr`                                   |                                29 | `GENROE`, `ESST1A`, `CSVGN1`, `IEELAL`                                                    |
| `Austrailian14bus\LF_Case04_R4_S\AU14GenModel.dyr`                                   |                                29 | `GENROE`, `ESST1A`, `CSVGN1`, `IEELAL`                                                    |
| `Austrailian14bus\LF_Case05_R4_S\AU14GenModel.dyr`                                   |                                29 | `GENROE`, `ESST1A`, `CSVGN1`, `IEELAL`                                                    |
| `Austrailian14bus\LF_Case06_R4_S\AU14GenModel.dyr`                                   |                                29 | `GENROE`, `ESST1A`, `CSVGN1`, `IEELAL`                                                    |
| `TwoAreaSystem\1.Benchmark_4ger_ESST1A_TGR_2015\Benchmark_4ger_33_2015.dyr`          |                                 8 | `ESST1A`, `GENROE`                                                                        |
| `TwoAreaSystem\2.Benchmark_4ger_ESST1A_noTGR_PSSmod_2015\Benchmark_4ger_33_2015.dyr` |                                 8 | `ESST1A`, `GENROE`                                                                        |
| `TwoAreaSystem\3.Benchmark_4ger_ESST1A_noTGR_PSSori_2015\Benchmark_4ger_33_2015.dyr` |                                 8 | `ESST1A`, `GENROE`                                                                        |
| `brazil7Gen\PSLF\Brazilian_7_bus_Equiv_Model.dyr`                                    |                                 5 | `GENSAE`                                                                                  |
| `brazil7Gen\PSSE\Brazilian_7_bus_Equiv_Model.dyr`                                    |                                 5 | `GENSAE`                                                                                  |
| `3mach-inf_bus\PSSE\ThreeMIB_Benchmark_System.dyr`                                   |                                 3 | `GENSAE`, `GENROE`                                                                        |

### [x] DYR-004: Decide compatibility behavior for EXAC1 `TB == 0`

- Resolution:
  - `TB = 0` now bypasses the EXAC1 lead-lag section when `TC = 0`; the lead-lag
    state is omitted and the regulator receives the lead-lag input directly.
  - `TB = 0` with nonzero `TC` is rejected during initialization.
  - The implementation reuses `LeadLagKernel` for the normal `TB > 0` path.
- Exercised by:
  - `Austrailian14bus\LF_Case01_R4_S\AU14GenModel.RAW`
    - `Austrailian14bus\LF_Case01_R4_S\AU14GenModel.dyr`
  - Same pattern for `LF_Case02_R4_S` through `LF_Case06_R4_S`.
- Regression result:
  - EXAC1 component and DYR import/Jacobian tests pass for both `TB > 0` and
    `TB = 0`.
  - The ACTIVSg2000 RAW+DYR smoke import now completes successfully after the
    ESAC1A field-order correction.

### [x] DYR-006: Resolve ACTIVSg10k degenerate dynamic-model cases

- Resolution:
  - EXAC1 `TA=0` uses an algebraic regulator state with the corresponding
    residual/Jacobian and bypassed-state layout.
  - Valid GENSAL records with `Xdp == Xdpp` are accepted through the
    degenerate branch rather than rejected as singular.
  - EXAC1/EXAC2 limiter roots project state consistently and rearm only after
    the solver advances when a root return does not change the limiter branch.
- Regression result:
  - The Release `GeneratorComponentTests` executable passes all 182 tests.
  - ACTIVSg10k initializes and reaches `t=1.03 s` in a 10 MW IDA load-step
    smoke run.
- Remaining validation:
  - Complete the requested 10-second disturbance run, compare an independent
    trajectory, and investigate the post-step IEEE Type-1/IEEEG1 root cascade.

### [ ] DYR-005: Improve generator matching diagnostics and compatibility

- Current behavior:
  - Supported model records can fail if no generator matches the DYR bus/id.
  - Bus200 aborts with `ESST3A requires an existing generator matching its bus and ID`.
- Work needed:
  - Audit RAW generator IDs vs DYR machine IDs.
  - Improve diagnostic with file, model, bus, id, and nearby generator candidates.
  - Decide whether additional legacy matching rules are needed.
- Exercised by:
  - `interpss\psse\v30\Bus200\200busV29-peak.raw`
    - `interpss\psse\v30\Bus200\200bus-gen-0805.dyr`
- Smoke result:
  - Aborts with `ESST3A requires an existing generator matching its bus and ID`.

## RAW / PSS/E power-flow gaps

Relevant source: `src/fileInput/gridDynReadRAW.cpp`.

The RAW reader skips sections mapped to `UNKNOWN`. Many files contain empty
section markers; the table below lists nonempty skipped sections found in the
corpus.

### [ ] RAW-001: Implement or explicitly diagnose FACTS device data

- Current behavior:
  - `BEGIN FACTS CONTROL DEVICE DATA` / `BEGIN FACTS DEVICE DATA` is skipped as
    an unknown section.
- Work needed:
  - Add FACTS device parsing/modeling, or emit a clear unsupported electrical
    device diagnostic.
- Exercised by:

| File                                                      | Records |
| --------------------------------------------------------- | ------: |
| `interpss\psse\v30\42bus_3winding_from_PSSE_V30.raw`      |       2 |
| `interpss\psse\v30\42bus_3winding_from_PSSE_V30_NoDC.raw` |       2 |

### [ ] RAW-002: Implement multi-terminal DC data

- Current behavior:
  - Two-terminal DC and VSC DC are handled, but multi-terminal DC is skipped.
- Work needed:
  - Add multi-terminal DC parsing/modeling, or emit a clear unsupported
    electrical device diagnostic.
- Exercised by:

| File                                                 | Records |
| ---------------------------------------------------- | ------: |
| `interpss\psse\v30\42bus_3winding_from_PSSE_V30.raw` |      14 |

### [ ] RAW-003: Implement multi-section line groups

- Current behavior:
  - Multi-section line groups are skipped as unknown.
- Work needed:
  - Parse the group definitions and connect them to branch records, or document
    why they are safe to ignore for current PF use.
- Exercised by:

| File                                                      | Records |
| --------------------------------------------------------- | ------: |
| `interpss\edispatch\CR113Bus.raw`                         |       1 |
| `interpss\edispatch\savnw.raw`                            |       2 |
| `interpss\psse\PSSE_GuideSample.raw`                      |       2 |
| `interpss\psse\v30\42bus_3winding_from_PSSE_V30.raw`      |       1 |
| `interpss\psse\v30\42bus_3winding_from_PSSE_V30_NoDC.raw` |       1 |

### [x] RAW-004: Preserve area interchange and inter-area transfer records

- Current behavior:
  - Area `ISW`, `PDES`, and `PTOL` are retained as area metadata, with MW values
    kept in MW at the reader boundary.
  - Inter-area transfer rows are stored on the root area with their endpoint
    IDs and resolved area pointers, transfer ID, and scheduled MW.
  - XML supports `<interareatransfer fromArea="1" toArea="2"
transferID="A" scheduledMW="50"/>` under the root `<griddyn>` element.
  - This is record keeping only. Actual transfer measurement and comparison
    with scheduled values remains future work.
- Exercised by:

| Section             | File                                                      | Records |
| ------------------- | --------------------------------------------------------- | ------: |
| Area interchange    | `interpss\psse\LFModel_testV26.raw`                       |       4 |
| Area interchange    | `pf.output.raw`                                           |       2 |
| Inter-area transfer | `interpss\edispatch\savnw.raw`                            |       4 |
| Inter-area transfer | `interpss\psse\PSSE_GuideSample.raw`                      |       4 |
| Inter-area transfer | `interpss\psse\v30\42bus_3winding_from_PSSE_V30.raw`      |       5 |
| Inter-area transfer | `interpss\psse\v30\42bus_3winding_from_PSSE_V30_NoDC.raw` |       3 |
| Inter-area transfer | `Texas2000\Texas2000_June2016.RAW`                        |      27 |

### [ ] RAW-005: Increase two-terminal and VSC DC model fidelity

- Standard two-terminal LCC records use physical bridge and resistive line
  equations. Capacitor-commutated records and remote converter controls are
  reported as unsupported.
- VSC equivalents start at zero active transfer. Converter `MODE=1` can add
  an AC voltage-control equation at a PQ terminal. Physical VSC active-power
  control, converter losses, and terminal limit enforcement remain open.
- Exercised by:
  - `interpss\psse\v30\42bus_3winding_from_PSSE_V30.raw`

## EPC / PSLF power-flow gaps

Relevant source: `src/fileInput/gridReadEPC.cpp`.

### [ ] EPC-001: Consume and model `dc converter` records

- Current behavior:
  - `dc bus` and `dc line` sections are read.
  - `dc converter` has an empty handler, so converter records remain effectively
    unconsumed/ignored.
  - Smoke run on `pslf\2tdc.epc` printed `converter` and then
    `unrecognized token 3` / `unrecognized token 4`.
- Work needed:
  - Parse converter records and attach them to the DC network, or consume the
    records with a clear unsupported-model diagnostic.
- Exercised by:

| File                    | DC buses | DC lines | DC converters |
| ----------------------- | -------: | -------: | ------------: |
| `pslf\2tdc.epc`         |        2 |        1 |             2 |
| `pslf\mtdc-PDCI-NS.epc` |       10 |        8 |             6 |
| `pslf\mtdc-PDCI-SN.epc` |       10 |        8 |             6 |

### [ ] EPC-002: Decide metadata preservation for ignored EPC sections

- Current behavior:
  - Several top-level metadata sections are intentionally ignored, including
    `area`, `zone`, `interface`, `substation`, `ba`, `owner`, `transaction`,
    `qtable`, and `z`.
  - `injgroup` / `injgrpelem` are ignored, with diagnostics only if nonempty.
- Work needed:
  - Decide whether to preserve area/zone/owner/interface/substation metadata.
  - Improve docs/diagnostics if these remain intentionally ignored.
- Exercised by:
  - `portugal.epc`
  - `PSERC-1.epc`
  - `UCTE_2002_Summer.EPC`
  - `illinois200\Illinois200.EPC`
  - `SouthCarolina500\SouthCarolina500.EPC`
  - `Texas2000\ACTIV_SG_2000.EPC`
  - `Texas2000\Texas2000_June2016.EPC`
  - `pslf\sample.epc`
  - `pslf\upfc.epc`

## MATPOWER / PSAT `.m` gaps

Relevant sources:

- `src/fileInput/readMatlabData.cpp`
- `src/fileInput/gridReadMatPower.cpp`
- `src/fileInput/gridReadPSAT.cpp`

### [ ] MATLAB-001: Decide treatment for MATPOWER optional fields

- Current behavior:
  - MATPOWER reader loads `baseMVA`, `bus`, `gen`, `branch`, and `gencost`.
  - `gencost` is a no-op unless the optimization library is enabled.
  - `bus_name` and `areas` are ignored.
- Work needed:
  - Preserve bus names as metadata/object names if desired.
  - Preserve or explicitly ignore `areas`.
  - Clarify `gencost` behavior when optimization support is not enabled.
- Exercised by:
  - `GBnetwork.m`: `mpc.areas`, `mpc.gencost`
  - `uiuc_150bus[1].m`: `mpc.gencost`, `mpc.bus_name`
  - `UIUC150\uiuc_150bus.m`: `mpc.gencost`, `mpc.bus_name`
  - `illinois200\Illinois200.m`: `mpc.gencost`, `mpc.bus_name`
  - `SouthCarolina500\SouthCarolina500.m`: `mpc.gencost`, `mpc.bus_name`
  - `Texas2000\case_ACTIV_SG_2000.m`: `mpc.gencost`, `mpc.bus_name`
  - `Texas2000\Texas2000_June2016.m`: `mpc.gencost`, `mpc.bus_name`
  - `case39_RCost.m`: `mpc.gencost`
- Not observed in this corpus:
  - `mpc.dcline`
  - `mpc.storage`
  - `mpc.busdc`
  - `mpc.branchdc`
  - `mpc.convdc`

### [ ] MATLAB-002: Fix or diagnose PSAT `d_iceland.m` import

- Current behavior:
  - `d_iceland.m` smoke run aborts with `failure to add object`.
  - It also contains dynamic arrays that are not in the PSAT loader identifier
    table.
- Work needed:
  - First isolate the add-object failure.
  - Then add or intentionally reject `Tg.con` and `Pss.con`.
- Exercised by:
  - `d_iceland.m`
- Dynamic arrays present:
  - `Bus.con`
  - `SW.con`
  - `PV.con`
  - `PQ.con`
  - `Shunt.con`
  - `Line.con`
  - `Syn.con`
  - `Exc.con`
  - `Tg.con`
  - `Pss.con`

### [ ] MATLAB-003: Implement PSAT turbine-governor and stabilizer arrays

- Current behavior:
  - `Tg.con` is present in source as a commented-out loader entry.
  - `Pss.con` is not present in the PSAT array identifier list.
- Work needed:
  - Add PSAT `Tg.con` loader support.
  - Add PSAT `Pss.con` loader support or diagnostics.
- Exercised by:
  - `d_iceland.m`

## Smoke-run notes

These were quick import checks, not full validation tests.

| Input                                                                            | Result                                                                              |
| -------------------------------------------------------------------------------- | ----------------------------------------------------------------------------------- |
| `39busCase\IEEE 39 bus.RAW` + `39busCase\IEEE 39 bus.dyr`                        | exit 0, no unknown model output                                                     |
| `pit_test_cases\IEEE39.raw` + `pit_test_cases\IEEE39.dyr`                        | exit 0, no unknown model output                                                     |
| `illinois200\Illinois200.RAW` + `illinois200\Illinois200_dynamics.dyr`           | exit 0, no unknown model output                                                     |
| `sim3-griddyn-config\powerflowWECC.raw` + `sim3-griddyn-config\dynamicsWECC.dyr` | exit 0, no unknown model output                                                     |
| `brazil7Gen\PSSE\Brazilian_7_bus_Equiv_Model.RAW` + `.dyr`                       | exit 0, skips 5 `GENSAE` records                                                    |
| `3mach-inf_bus\PSSE\ThreeMIB_Benchmark_System.RAW` + `.dyr`                      | Historical run skipped `GENSAE` / `GENROE`; rerun to validate the new GENROE loader |
| `TwoAreaSystem\*\Benchmark_4ger_33_2015.RAW` + `.dyr`                            | Historical run skipped `GENROE` / `ESST1A`; rerun to validate the new GENROE loader |
| `Austrailian14bus\LF_Case01-06_R4_S\AU14GenModel.RAW` + `.dyr`                   | exit -5, `EXAC1 TB must be positive and finite`                                     |
| `interpss\psse\v30\Bus200\200busV29-peak.raw` + `200bus-gen-0805.dyr`            | exit -5, `ESST3A requires an existing generator matching its bus and ID`            |
| `interpss\psse\v30\42bus_3winding_from_PSSE_V30.raw`                             | exit 0, 49 buses and 63 links; default power flow converged                         |
| `interpss\ucte\IEEE14.uct`                                                       | exit 0, empty model                                                                 |
| `interpss\ieee_format\ieee14.ieee`                                               | exit 0, empty model                                                                 |
| `interpss\ieee_format\ieee300Bus.txt`                                            | exit 0, 300 buses loaded                                                            |
| `RTS96\branch_data.txt`                                                          | exit -5, `unable to convert string`                                                 |
| `TDC_test1\case5_mod.m`                                                          | exit 0, 5 buses loaded                                                              |
| `d_iceland.m`                                                                    | exit -5, `failure to add object`                                                    |

Status update (2026-11-25): the native UEL1, UEL2C, OEL3C, and OEL4C paths
were expanded with feedback, filters, gain selection, signed pickup/recovery,
and PI/lead-lag limits. Explicit positional DYR/DYD layouts now instantiate
these models. See [UEL/OEL model notes](uel-oel-models.md) for parameter order,
exciter compatibility, the ST7C/VFB host export, and pending vendor
layout/trajectory validation. These model names are absent from the current
test-case DYR inventory; they extend library coverage beyond that corpus.

Status update (2026-12-08): native ST6B/ESST6B, ST7B/ESST7B, and ST7C
support now includes distinct positional DYR/compact DYD layouts. The
parameter-free ESST6B and ESST7B records in `pslf/test21exc-V161.dyd` import
with documented sample profiles and an explicit warning that PSLF 16.1
defaults are unverified. ST7C's limited-reference VFB exporter enables
coupled UEL2C with nonzero KFB. See [ST6/ST7 notes](st6-st7-exciters.md)
for the ST6B fault and ST7B/ST7C reference-pulse comparisons and the
remaining PSLF layout and trajectory gaps.

Status update (2026-12-14): WSIEG1, WEHGOV, and legacy ESAC8B now have
separate native models and explicit positional DYR/DYD layouts. WSIEG1
supports 36/34 fields, WEHGOV 50/36 fields, and ESAC8B exactly 15 fields
with KA before TA. See [model notes](wsieg1-wehgov-esac8b-models.md) for
reference defaults, initialization conventions, supported curves and the
remaining vendor-default and independent-trajectory limitations. The refreshed corpus scan has
573 DYR records without name dispatch, down from 816 before IEELBL and these
controllers. MOTOR1 remains deferred.

The controller follow-up now implements WSIEG1 DB2 backlash with retained
reversal history and servo feedback, WEHGOV settled zero-flow initialization
and shutdown/restart, and explicit DYD `def` reference profiles for all three.
The profiles emit provenance warnings; verified PSLF-version defaults remain
unavailable. The hydraulic closure is a documented GridDyn extension, with
abrupt-closure water hammer and independent vendor parity still outside the
validation. See the model notes for the new root, Jacobian, and coupled tests.

The controllers and their shared governor dynamics also use the merged
`SignalMath` API (`value`, `state`, `input`). The compatibility fix removes the
older governor member names and signed/unsigned loop comparisons that failed
Clang's `-Werror` build. See [shared controller signal math](signal-math.md)
for the migration and validation guidance.
