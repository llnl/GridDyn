# DYR/DYD missing names and next priorities

Working scope: PSS/E DYR and PSLF DYD import and native dynamic-model
compatibility. GIC, SEQ, and native InterPSS format import are outside the
current priorities. InterPSS remains useful as a comparison source.

The six-model wave is implemented: **URST5T, EXDC1, GENTPF, MOTOR1,
CIMTR2, and CIM5BL** now have native models, factories, explicit DYR/DYD
schemas, and tests. See [equations and validation](six-additional-dynamic-models.md).

The refreshed inventory contains **555 missing DYR dispatch records in 23
names** and **11 missing DYD dispatch records in 7 names**, down from 573/26
and 21/10. Counts exclude out-of-service records and exact-byte duplicate
files; they do not establish equation or trajectory coverage.

## Missing DYR names

### Base.dyr — 46 records

| Name                      | Records | Main work                                             |
| ------------------------- | ------: | ----------------------------------------------------- |
| CRCMGV                    |      24 | Exact schema and cross-machine coupling.              |
| WESGOV                    |       6 | Dedicated governor equations and reader.              |
| TGOV2                     |       5 | Dedicated governor variant and reader.                |
| PTIST3                    |       5 | Legacy stabilizer/control equations and measurements. |
| PTIST1                    |       3 | Legacy stabilizer/control equations and measurements. |
| HYGOV2                    |       1 | Dedicated hydro-governor variant.                     |
| SYSANG                    |       1 | Reference-angle/measurement semantics.                |
| CSTATC, wrapped by USRMDL |       1 | User-model source or exact equations.                 |

### AESO archive — 115 records per export

The archive contains v32 and v33 DYR exports of an overlapping machine
population. Counts below are **per export**, not summed across versions.

| Name            | Records per export | Main work                                                         |
| --------------- | -----------------: | ----------------------------------------------------------------- |
| REXSYS          |                 51 | Exact 31-parameter excitation-system equations and reader.        |
| EX2000          |                 23 | Exact 47-parameter excitation-system equations and reader.        |
| WSHYGP          |                 10 | Dedicated hydro-governor variant.                                 |
| CSSCS1          |                 10 | Exact control/device schema and equations.                        |
| MAXEX2          |                  5 | Excitation limiter.                                               |
| STAB4           |                  5 | Stabilizer variant.                                               |
| CSTATT          |                  5 | Exact device/control schema and equations.                        |
| WSHYDD          |                  2 | Dedicated hydro-governor variant.                                 |
| CHESVC / CHSVCT |                  2 | v32/v33 names respectively; verify equivalence and device schema. |
| PIDGOV          |                  1 | Dedicated hydro/control variant.                                  |
| MAXEX1          |                  1 | Excitation limiter.                                               |

The CHESVC/CHSVCT pair accounts for two distinct inventory names, although
each export uses only one of them.

### Legacy comparison case — 279 records

These occur in `interpss/psse/v30/Bus200/200bus-gen-0805.dyr`:

| Name   | Records | Main work                                                   |
| ------ | ------: | ----------------------------------------------------------- |
| DISTR1 |     229 | Distribution-oriented family; lower transmission priority.  |
| CGEN1  |      31 | Dedicated machine family with exact equations still needed. |
| OEX12T |      19 | Legacy protection/limiter definition.                       |

This file is ordinary PSS/E DYR, so these gaps are separate from reading
native InterPSS formats. They are lower priority because they appear only in
this old comparison case and need further documentation.

## Missing DYD names

| Name   | Records | Case                | Main work                                                              |
| ------ | ------: | ------------------- | ---------------------------------------------------------------------- |
| GENCC  |       4 | t3ps.dyd, t3ps1.dyd | Cross-compound machine and coupling.                                   |
| DCMT   |       2 | mtdc-PDCI.dyd       | Multiterminal DC dynamics with physical network/converter integration. |
| DC2T   |       1 | 2tdc.dyd            | Two-terminal HVDC dynamics.                                            |
| ESDC3A |       1 | test21exc-V161.dyd  | Dedicated exciter and source-version defaults.                         |
| EXELI2 |       1 | test21exc-V161.dyd  | Dedicated exciter and source-version defaults.                         |
| UPFC   |       1 | upfc.dyd            | Static FACTS device plus dynamics.                                     |
| EPCMOD |       1 | upfc.dyd            | Exact relationship to the static device and UPFC dynamics.             |

All case paths in this table are under `pslf/`. The four EXDC1 and four GENCC
records are across two case variants, not proof of four independent machines.
Adding EXDC1 alone will not make those whole cases runnable while GENCC is
missing. Likewise GENTPF alone does not close the 2tdc case's DC2T gap.

## Recommended sequence after the six-model wave

| Order | Work                                                      | Why next                                                                                                                                                                                      |
| ----- | --------------------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| 1     | REXSYS and EX2000 reference collection                    | Largest excitation gaps: 51 and 23 AESO machines per export. Obtain exact vendor diagrams, saturation, limiter/control topology, and all parameter/default definitions before implementation. |
| 2     | WSHYGP, WSHYDD, PIDGOV                                    | Highest-impact remaining hydro-governor group; establish exact curves, variants, controls, and positional schemas.                                                                            |
| 3     | WESGOV, TGOV2, HYGOV2                                     | Focused Base.dyr governor gaps; use dedicated variant definitions rather than name aliases.                                                                                                   |
| 4     | MAXEX1/MAXEX2, STAB4, PTIST1/PTIST3                       | Limiter and stabilizer definitions, measurement selection, and event/timer behavior.                                                                                                          |
| 5     | CRCMGV/GENCC, CSSCS1/CSTATT, CHESVC/CHSVCT, CSTATC/SYSANG | Dedicated equipment/cross-machine design and exact vendor or user-model definitions.                                                                                                          |

Keep DCMT/DC2T and UPFC/EPCMOD behind physical converter/device and static
network integration. ESDC3A/EXELI2 and already-dispatched DYD `def` records
need source-version profiles. The older Bus200 DISTR1/CGEN1/OEX12T population
remains a lower-priority comparison source.

All remaining missing names need additional definition, schema, or architecture
work; the six models with established equation foundations are now implemented.
The accepted schemas and known compatibility boundaries are documented in the
[six-model guide](six-additional-dynamic-models.md). Independent vendor
trajectories remain a validation workstream for those implementations.

## Additional model definition/research required

| Group                         | Names                                                                 | Missing information                                                                                                             |
| ----------------------------- | --------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------- |
| Excitation systems            | REXSYS, EX2000                                                        | Exact vendor diagrams and parameter/default definitions.                                                                        |
| Governors                     | WSHYGP, WSHYDD, PIDGOV, WESGOV, TGOV2, HYGOV2                         | Variant-specific equations, curves, controls, and positional schemas. Generic PID or hydro models do not establish equivalence. |
| Stabilizers/limiters          | STAB4, PTIST1, PTIST3, MAXEX1, MAXEX2                                 | Exact signal selection, limiter logic, timers, and parameter definitions.                                                       |
| Cross-machine models          | GENCC, CRCMGV                                                         | Exact machine/control definitions and coupling architecture.                                                                    |
| Legacy/device definitions     | CSSCS1, CSTATT, CHESVC, CHSVCT, CSTATC, SYSANG, CGEN1, DISTR1, OEX12T | Exact schemas, equations, scopes, and dependencies; CSTATC additionally needs user-model source or equivalent documentation.    |
| Default-only exciter examples | ESDC3A, EXELI2                                                        | Exact equations and source-version default parameters; the corpus only supplies def.                                            |
| DC/FACTS dynamics             | DC2T, DCMT, UPFC, EPCMOD                                              | Device/converter dynamics, topology, controls, and static-device integration.                                                   |

The already-dispatched models' missing PSLF `def` profiles also require
source-version default research. Their equations are implemented, but the
files do not supply enough parameters to recover those profiles.

## Import limitations beyond missing names

- `pslf/test21exc-V161.dyd` uses `def` records for already-dispatched ESDC1A,
  ESDC2A, ESAC2A, ESAC3A, ESAC7B, and EXPIC1. Add explicitly documented
  PSLF-version profiles or require expanded parameters; arbitrary defaults
  do not reproduce the case. This is a useful focused reader workstream
  alongside the missing-name additions.
- The original `pslf/motor.dyd` also exposes an existing EXST1 TR=0 import gap; the focused regression fixture uses default excitation on those machines.
- Some implemented DYD paths accept only specified compact layouts and omit
  broader selectors/trailers. Existing ST5B/ST6B/ST7B and
  WSIEG1/WEHGOV/ESAC8B reference-default profiles still need independent
  PSLF-version default/trajectory validation.
- Nonzero IEEEST input delay, ESAC1A speed multiplication, and broader HYGOV
  extension behavior remain gaps, but the relevant corpus fields are zero.
  They should follow active missing names for this corpus.
- LSDT1 (46), VMETR (35), and FMETR (13) are intentionally ignored DYD
  measurement records. They are not implemented models, but have lower
  priority for restoring the electrical dynamics than the names above.

Completion for each addition should include strict positional/header mapping,
correct static equipment and MVA-base association, equilibrium and Jacobian
checks, and independent disturbance/limit-transition comparisons. Whole-case
convergence alone is insufficient.

The detailed source inventory and locations are in
[the main coverage review](test-case-coverage-refresh-2026-12.md) and local
`output/six-model-integration/coverage/dynamic-models.tsv`. See also
[the MOTOR1 assessment](motor1-dyd-assessment.md).
