# FSKIT retirement and coupling boundary

FSKIT is retired from GridDyn. This change removes the FSKIT source tree, its
CMake discovery/configuration, the generated `GRIDDYN_ENABLE_FSKIT`
configuration symbol, and the legacy FSKIT/NS-3 test fixtures. There is no
compatibility shim and new code must not add one.

HELICS is GridDyn's supported co-simulation interface. The optional runner
registers interfaces from a federate configuration, advances GridDyn at HELICS
time grants, and exchanges values, messages, queries, and commands through its
bindings. See the [HELICS build and configuration guide](https://griddyn.readthedocs.io/en/latest/building.html#build-and-run-with-helics).
The [HELICS integration tests](https://github.com/LLNL/GridDyn/blob/main/test/helicsTests/testHelicsConfig.cpp)
run through the `HELICS` CTest label in HELICS-enabled builds and CI.

## Merge boundary

The retirement is complete when all of the following remain true:

- no tracked source, build, configuration, or active test file references
  `FSKIT`; this note is the intentional historical documentation reference;
- a default CMake configure/build succeeds without an FSKIT package;
- the normal component tests do not depend on the deleted coupling fixtures;
- HELICS remains an explicit optional feature and is validated by its own CI
  or opt-in test path when enabled.

Downstream applications that included FSKIT headers or enabled the old build
option require migration at their boundary. This merge does not attempt to
translate those applications automatically.

## Maintenance

When migrating a downstream integration, check for references to the removed
FSKIT CMake option, configuration macro, headers, and test fixtures. Keep the
retirement checks above alongside changes to the GridDyn coupling interface.
