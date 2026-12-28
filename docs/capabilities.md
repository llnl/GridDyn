# Capabilities and limits

This page summarizes the Python package surface documented for the current
release. GridDyn's C++ application and optional libraries expose additional
features that are selected at build time.

| Workflow           | Current Python support                                                                                                                               |
| ------------------ | ---------------------------------------------------------------------------------------------------------------------------------------------------- |
| Load a network     | Load extension-selected input formats. See the [reader list](https://griddyn.readthedocs.io/en/latest/python-interface.html#load-and-run-a-network). |
| Power flow         | Run the steady-state power-flow solver and inspect bus, generator, and other object collections.                                                     |
| Dynamic simulation | Initialize and advance time-domain simulation; inspect recorder samples in memory or write them to files.                                            |
| Network edits      | Read and set supported model parameters, including numeric values with unit conversion.                                                              |
| File output        | Write PYPOWER/MATPOWER static cases and CSV/XML power-flow result summaries through `Simulation.write_file()`.                                       |
| Optimal power flow | Run DC OPF with convex quadratic and piecewise-linear generator costs when built with the optimization library.                                      |

Current Python API boundaries include no AC OPF, integer unit commitment,
or general network-construction API. Nonconvex piecewise costs need the HiGHS
backend; cubic polynomial costs remain unsupported. The
static case exporters omit dynamic models, controls, relays, and events.
Unsupported export data may be reported in the warnings returned by
`Simulation.write_file()`.

PYPOWER is not a GridDyn dependency. It is only needed if an application wants
to load or execute the exported Python case file with PYPOWER itself. For
examples and details, see the [Python interface guide](python-interface.md).

## Unreleased source-model updates

Development source builds include the following recent dynamic-import
additions. These are source changes recorded in the changelog, rather than a
claim that every published wheel already contains them.

| Model  | New source support                                                                                           |
| ------ | ------------------------------------------------------------------------------------------------------------ |
| WSIEG1 | Steam governor; 36/34-field DYR/DYD lists, cross-compound outputs and DB2 backlash.                          |
| WEHGOV | Hydro governor; 50/36-field DYR/DYD curves and settled zero-flow shutdown/restart.                           |
| ESAC8B | Separate legacy 15-field exciter with KA before TA; distinct from AC8B.                                      |
| IEELBL | Existing IEEL characteristic attached to bus loads through 14-field DYR records; bus scope overrides IEELAL. |
| URST5T | Ten-field exciter with two lead-lags and rectifier loading after the firing lag.                             |
| EXDC1  | Sixteen-field DC exciter with saturation, speed scaling, and optional TF2 feedback lag.                      |
| GENTPF | Nineteen-field Type-F synchronous machine, with native voltage compensation.                                 |
| MOTOR1 | Twelve-field PSLF transient induction motor; replaces its negative-output generator carrier.                 |
| CIMTR2 | Twelve-field transient/subtransient induction motor; replaces its negative-output generator carrier.         |
| CIM5BL | Twenty-field bus-load induction motor with circuit types A/B and delayed disconnection.                      |

Explicit DYD `def` records for the three controllers load documented reference
profiles and report their provenance. Verified PSLF-version defaults and
independent vendor trajectories remain pending. WEHGOV's settled-closure
extension does not model abrupt-closure water hammer. The six additional
models accept explicit positional DYR/DYD records. Their broader source-version
defaults and vendor trajectory comparisons remain pending; MOTOR1's modern
reconnection and subtransient trailers are outside the twelve-field schema.
See [model equations, schemas, and validation](developer-guide/six-additional-dynamic-models.md).

For PSS/E RAW and PowerWorld EPC transformer imports, GridDyn represents a
three-winding transformer as a star bus and three links. The readers convert
winding voltage bases and impedance corrections into the network equivalents.
Case-specific controls and unsupported variants still require validation.

Parameter mappings, evidence, and remaining implementation work are in the
repository's [developer guide](https://github.com/LLNL/GridDyn/blob/main/docs/developer-guide/index.md).
