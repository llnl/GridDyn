# Developer guide and engineering notes

This section collects implementation references, compatibility assessments,
validation records, and work plans for GridDyn contributors. The pages range
from maintained interface descriptions to dated investigations; each page
states its scope and source snapshot where that distinction matters.

Start with the [style guide](style.md) for conventions. The
[naming migration plan](naming-migration-plan.md) records the completed
alignment campaign and summarizes its historical inventory snapshots.

## Architecture and reusable APIs

- [Bus models](bus-models.md)
- [Model parameters and declarations](model-parameters.md)
- [Composite load framework](composite-load-framework.md)
- [Load protection latch updates](load-protection-latch-updates.md)
- [Control signal routing](control-signal-routing.md)
- [Shared controller signal math](signal-math.md)
- [Renewable generator architecture](renewable-generator-architecture-refinement.md)
- [Optimizer framework work plan](optimizer-work-plan.md)
- [AC state estimation plan](state-estimation-plan.md)
- [Reader elements](reader-elements.md)
- [Checkpointing and restore boundaries](checkpointing.md)
- [HDF5 state, diagnostic and recorder output](binary-state-output.md)
- [HDF5 integration assessment](hdf5-integration-assessment.md)

## Model implementation references

- [CSVGN1 static var source](csvgn1-model.md)
- [EPCGEN reference](epcgen-reference.md)
- [ESAC5A exciter](esac5a-model.md)
- [ESST2A exciter](esst2a-model.md)
- [Exciter model descriptions](exciter-model-description.md)
- [Legacy Type 2, AC3 and ST3 exciters](legacy-exciter-models.md)
- [Type 4 rheostat and ST5B exciters](rheostat-st5b-models.md)
- [Type 5 and compound-source exciters](type5-compound-exciters.md)
- [ST6/ST7 static exciters and ST7C VFB export](st6-st7-exciters.md)
- [Component model descriptions](component-model-descriptions.md)
- [COMP compensation model](comp-model.md)
- [Governor variants](governor-variants.md)
- [GPWSCC reference](gpwscc-reference.md)
- [IEEEG3, WPIDHY and MNLEX2](ieeeg3-wpidhy-mnlex2-models.md)
- [WSIEG1, WEHGOV and legacy ESAC8B](wsieg1-wehgov-esac8b-models.md)
- [IEELBL bus-load DYR compatibility](ieelbl-dyr-compatibility.md)
- [URST5T, EXDC1, GENTPF, MOTOR1, CIMTR2, and CIM5BL](six-additional-dynamic-models.md)
- [DQ induction motor](motor-dq-model.md)
- [PSS2B and ESAC2A](pss2b-esac2a-models.md)
- [SCRX and ESAC6A](scrx-esac6a-model-spec.md)
- [SHAFT5 torsional shaft](shaft5-model.md)
- [STAB2A stabilizer](stab2a-model.md)
- [TIOCR1 DYR compatibility](tiocr1-dyr-compatibility.md)
- [Underexcitation and overexcitation limiters](uel-oel-models.md)

## Input and compatibility assessments

- [ACTIVSg DYR compatibility](activsg-dyr-compatibility-plan.md)
- [ANDES compatibility](andes-compatibility.md)
- [FSKIT retirement](fskit-retirement.md)
- [GridKit induction motor assessment](gridkit-induction-motor-assessment.md)
- [PSLF MOTOR1 import boundary](motor1-dyd-assessment.md)
- [OpenIPSL compatibility](openipsl-compatibility.md)
- [PowerDynamics compatibility](powerdynamics-compatibility.md)
- [PowerWorld AUX reader](powerworld-aux-reader.md)
- [PSS/E RAW DC power-flow support](psse-raw-dc-compatibility.md)
- [RAW model coverage worklist](raw-model-coverage-worklist.md)
- [SyntheticUSA compatibility](syntheticusa-compatibility.md)
- [Test case import gaps](test-case-import-gap-worklist.md)
- [Current external test-case coverage](test-case-coverage-refresh-2026-12.md)
- [DYR/DYD missing names and next priorities](dyr-dyd-next-models-2026-12.md)
- [Further external-case models and capabilities (December 23)](external-case-capability-review-2026-12-23.md)
- [WECC model coverage](wecc-model-coverage-audit.md)

## Validation and investigations

- [ACTIVSg10k three-winding transformer investigation](activsg10k-three-winding-investigation.md)
- [ACTIVSg25k dynamics investigation](activsg25k-dynamic-investigation.md)
- [ACTIVSg25k dynamic model audit](activsg25k-dynamics-audit.md)
- [GenModel8 review](genmodel8-review.md)
- [IDA initial-condition diagnostics](ida-initial-condition-diagnostics.md)
- [Model consistency review (December 2026)](model-review-2026-12.md)
- [Partitioned solver performance benchmark](partitioned-solver-performance-benchmark.md)
- [Power-flow validation follow-ups](powerflow-validation-followups.md)

## Development process

- [Test architecture and commands](test-architecture.md)
- [Dynamic test coverage and organization review](dynamic-test-review.md)
- [Command interface](../command-interface.md)
- [Changelog](https://github.com/LLNL/GridDyn/blob/main/CHANGELOG.md)
- [Naming migration plan](naming-migration-plan.md)
- [Style guide](style.md)

Case-specific investigations are retained as engineering records. Check their
dates and stated evidence before using them as a description of current
behavior; source code, tests, and current compatibility pages are the authority
for implemented behavior.
