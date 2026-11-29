# Building GridDyn

GridDyn uses CMake 3.28 or newer and requires a 64-bit C++23 toolchain. The
minimum compiler versions checked by CMake are GCC 14 and Clang 18. On Windows,
use a Visual Studio toolset with C++23 support. The project CI also builds with
Visual Studio; the exact generator depends on the installed Visual Studio
version.

The repository tracks SUNDIALS and HDF5 as submodules. Initialize submodules
when cloning and install the platform development package for Boost.
The default sparse solver configuration uses SuiteSparse/KLU. CMake can use an
installed copy or build the bundled copy with
`-DGRIDDYN_SUITESPARSE_FORCE_SUBPROJECT=ON`.
The continuous integration configuration is another reference for the
currently exercised Linux dependencies and options.

## Configure and build on Windows

From a Visual Studio developer command prompt or a shell where CMake can find
the Visual Studio installation:

```powershell
cmake -S . -B build -G "Visual Studio 17 2022" -A x64 -DGRIDDYN_ENABLE_FMI=OFF -DGRIDDYN_BUILD_TESTS=OFF
cmake --build build --config Release --parallel 4
```

Select the generator that matches the Visual Studio version installed on your
system. CMake may also configure the project through Visual Studio's CMake
workflow.

## Configure and build on Linux

With CMake, Ninja, a supported compiler, Boost, and SuiteSparse/KLU installed:

```bash
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DGRIDDYN_ENABLE_FMI=OFF -DGRIDDYN_BUILD_TESTS=OFF
cmake --build build --parallel
```

Optional features such as FMI, HELICS, networking, optimization, and extra
solvers are controlled by `GRIDDYN_*` CMake options. Check the top-level
CMakeLists.txt and the relevant integration documentation before enabling an
optional component; available settings can change as integrations evolve.

## Build and run with HELICS

GridDyn uses HELICS 3.7.1 or newer from the 3.x series. Build HELICS with
`HELICS_BUILD_CXX_SHARED_LIB=ON` and use the same compiler and build
configuration for both projects. The executable and integration tests link
the native C++ library.

On Linux, also configure HELICS with `-DCMAKE_CXX_VISIBILITY_PRESET=hidden`
and `-DCMAKE_VISIBILITY_INLINES_HIDDEN=ON`. This keeps HELICS's copy of CLI11
private when GridDyn links its own copy.

```sh
cmake -S . -B build -DGRIDDYN_ENABLE_HELICS_EXECUTABLE=ON -DHELICS_INSTALL_PATH=/path/to/helics
cmake --build build --config Release --target gridDynMain HelicsTests --parallel 4
ctest --test-dir build -C Release --output-on-failure -L HELICS
```

CTest runs each HELICS case in its own process to isolate broker and core state.

The {download}`all-bindings JSON example <../examples/helics/all_bindings.json>`
shows all GridDyn HELICS binding forms together, including scalar, complex,
vector, and string values, one-way and bidirectional endpoints, and a relay
communicator. It runs as a single federate with local targets and starts its
own broker.

```sh
gridDynMain examples/helics/all_bindings.json
```

For native HELICS options such as timing, logging, transport, filters, and
translators, see the [all-options JSON sample in the HELICS 3.7.1 configuration reference](https://github.com/GMLC-TDC/HELICS/blob/v3.7.1/docs/references/configuration_options_reference.md#sample-configurations).

In a GridDyn JSON model, put the federate configuration in a top-level
`helics` object. It accepts the same fields as a standalone HELICS JSON file.

```json
{
  "name": "grid_model",
  "helics": {
    "name": "transmission",
    "coreType": "zmq",
    "publications": [
      {
        "key": "load_power",
        "type": "double",
        "unit": "MW",
        "info": { "object": "bus2::load", "property": "p" }
      }
    ]
  }
}
```

In a GridDyn XML model, add a top-level reference to a HELICS JSON or TOML file.
GridDyn resolves relative paths from the XML file that declares the reference.

```xml
<griddyn name="grid_model">
    <helics config="federate.toml"/>
</griddyn>
```

A model declaration starts HELICS automatically in a HELICS-enabled
`gridDynMain`. To supply a standalone federation file or override the model's
declaration for a run, pass `--helics-config`.

```sh
gridDynMain --helics-config federate.json model.xml
```

HELICS loads the file and registers its interfaces, targets, units, and timing
options. GridDyn resolves the `object` and `property` in each interface's
`info` field. For example, this subscription updates the load's active power
using the subscription's configured units.

```json
{
  "key": "controller/load_command",
  "unit": "MW",
  "info": { "object": "bus2::load", "property": "p" }
}
```

JSON accepts an object or a string containing JSON. In TOML, write `info` as a
string containing JSON. Publications read GridDyn measurements or string
properties. Subscriptions write editable scalar properties when HELICS delivers
an update. For a complex value, use `property` for the real component and
`imaginary_property` for the imaginary component of the same object. For a
vector input, set the zero-based `element` to copy one entry into `property`.
Endpoints send or receive a scalar as plain text. A mapping with
`object` and `property` sends when the endpoint has a default destination and
receives otherwise. Use `publication_info` and `subscription_info` mappings
for a bidirectional endpoint. GridDyn skips empty `info` fields and reports
invalid mappings by interface name.

To carry GridDyn communicator traffic, put the communicator's registered name
in the endpoint's `info`. For a relay, use its `commname` with a basic
communicator.

```json
{
  "name": "control",
  "destination": "controller/commands",
  "info": { "communicator": "load_controller" }
}
```

Messages addressed to a local communicator still use GridDyn's local router.
For HELICS traffic, use the remote endpoint's name as the destination or
send to the endpoint's configured default by leaving the destination empty.
GridDyn maps each incoming HELICS source to a numeric sender ID so relay
responses and other replies can use their existing message APIs. The payload
uses the portable binary `CommMessage` format from `toDataString()` and
`fromDataString()`.

HELICS time zero corresponds to the GridDyn model's start time. GridDyn
publishes its initialized values, then exchanges data at HELICS time grants.
Set a HELICS `period` for regular exchanges between model events. For existing
models with XML-defined HELICS objects, move the interface declarations to the
federate file and map them to ordinary GridDyn objects. Configure any ramping
or interpolation in the model or its controller.

## Install and find the command-line executable

After building `gridDynMain`, install GridDyn with `cmake --install build`
(add `--config Release` for a multi-configuration generator). The installed
`GRIDDYN` CMake package exports `Griddyn::gridDynMain` as an imported executable
target. A downstream CMake project can locate it without linking to GridDyn's
internal static libraries:

```cmake
find_package(GRIDDYN 0.13 CONFIG REQUIRED)
add_custom_target(show_griddyn_version
    COMMAND $<TARGET_FILE:Griddyn::gridDynMain> --version
    VERBATIM)
```

Set `CMAKE_PREFIX_PATH` to the installation prefix if CMake does not find the
package automatically. The executable and its package files are in the
`applications` install component. The Python wheel contains the Python extension;
it does not install this command-line executable.

## Run the C++ test suite

For a test-enabled build, configure with `-DBUILD_TESTING=ON` and
`-DGRIDDYN_BUILD_TESTS=ON`, build, then run the registered continuous tests:

```bash
ctest --test-dir build --output-on-failure -L Continuous
```

The CI workflow is the reference for compiler-specific flags and the test
labels used in automation.

## Build the Python package from source

The published package requires Python 3.13 or newer. From the repository root,
install the Python build frontend and build a wheel:

```bash
python -m pip install build
python -m build --wheel
```

Source wheel builds use the C++ and CMake dependencies described above.
PyPI wheels avoid local compilation when a compatible wheel is available.
The [Python installation guide](installation.md) covers the normal user path.

## Generate the C++ API reference

The Doxygen target produces HTML. Set an output directory outside the source
tree, configure with Doxygen enabled, then build the `doc` target. For example,
from PowerShell:

```powershell
$doxygenOutput = Join-Path (Get-Location) "build\doxygen-html"
cmake -S . -B build -DGRIDDYN_ENABLE_DOXYGEN=ON "-DDOXYGEN_OUTPUT_DIR=$doxygenOutput"
cmake --build build --config Release --target doc --parallel 4
```

Open `build\doxygen-html\html\index.html` after the build. Doxygen warnings
remain enabled and are written to `build\doxygen_warnings.log` so the complete
audit can be reviewed without filling the build console. The warning inventory
and planned cleanup are tracked in the
[documentation release plan](documentation-release-plan.md).

## Build the user guides

Read the Docs builds the Sphinx guides from `docs/` using Python 3.14.
In a Python 3.14 environment, run the same pinned tools from the repository root.

```sh
python -m pip install -r docs/requirements.txt
python -m sphinx -W -n -b html docs build/sphinx
```

Open `build/sphinx/index.html` for the generated user guides. Use the
Doxygen target above for the C++ reference.
