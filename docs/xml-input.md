# GridDyn XML inputs

GridDyn XML is the project-specific input format for building a simulation from
GridDyn objects. It describes the model hierarchy and supports GridDyn-specific
reader features. The Python package also reads supported MATPOWER cases; see
[Capabilities and limits](capabilities.md) for that interface. For Python file
loading, see
[Load and run a network](https://griddyn.readthedocs.io/en/latest/python-interface.html#load-and-run-a-network).

## Network structure

The root `<griddyn>` element represents the simulation. Buses are named with a
`name` attribute. Loads and generators are nested under their bus, while links
connect named buses from the root. Model values are commonly written as child
elements:

```xml
<?xml version="1.0" encoding="utf-8"?>
<griddyn name="two_bus" version="0.0.1">
  <bus name="bus1">
    <type>SLK</type>
    <angle>0</angle>
    <voltage>1.05</voltage>
    <generator name="gen1"></generator>
    <load name="load1">
      <P>1.15</P>
      <Q>0.31</Q>
    </load>
  </bus>
  <bus name="bus2">
    <load name="load2">
      <P>0.45</P>
      <Q>0.2</Q>
    </load>
  </bus>
  <link name="bus1_to_bus2" from="bus1" to="bus2">
    <b>0.1273164</b>
    <r>0.083931984</r>
    <x>0.518336712</x>
  </link>
  <flags>powerflow_only</flags>
</griddyn>
```

This example follows the current
[two-bus case](https://github.com/LLNL/GridDyn/blob/main/examples/two_bus_example.xml).
The `from` and `to` values refer to bus names. `powerflow_only` asks the
simulation to stop after the power-flow solve. Component and model fields vary
by object type, so use an example for the model you are configuring as a guide
to supported settings.

## Dynamic models and output

Dynamic configuration is nested under the component it belongs to. For
example, a generator can contain a dynamic model, and an event on a load can
change that load during a run. A recorder selects fields and a sampling period;
Python can read its samples in memory, and an optional output setting writes
them to a file. The current
[two-bus dynamic example](https://github.com/LLNL/GridDyn/blob/main/examples/two_bus_dynamic_example.xml)
shows these pieces together:

```xml
<griddyn name="2bus_test" version="0.0.1">
  <bus name="bus1">
    <type>SLK</type>
    <angle>0</angle>
    <voltage>1.05</voltage>
    <generator name="gen1">
      <dynmodel>typical</dynmodel>
      <pmax>4</pmax>
    </generator>
    <load name="load1">
      <P>1.15</P>
      <Q>0.31</Q>
      <event>@1|p=1.1</event>
    </load>
  </bus>
  <bus name="bus2">
    <load name="load2">
      <P>0.45</P>
      <Q>0.2</Q>
    </load>
  </bus>
  <link from="bus1" name="bus1_to_bus2" to="bus2">
    <b>0.1273164</b>
    <r>0.083931984</r>
    <x>0.518336712</x>
  </link>
  <timestop>10</timestop>
  <recorder period="0.05" field="auto">
    <file>twobusdynout.csv</file>
  </recorder>
</griddyn>
```

See [Recorders and grabbers](recorders-and-grabbers.md) for field expressions,
sampling settings, unit conversion, file output, autosave, and reset behavior.
The [expression reference](grabber-expressions.md) lists supported functions
and operators; [fields and selectors](grabber-fields.md) describes target
fields, aliases, vectors, and selection scope.

## Imports and reader directives

An XML input can import other files, including supported power-system data
files. For example, the repository's
[179-bus dynamic case](https://github.com/LLNL/GridDyn/blob/main/examples/179busDynamicTest.xml)
imports network and dynamic data before adding GridDyn-specific events and
recorders.

GridDyn XML also provides reader directives for reusable custom fragments,
arrays, parameter definitions, and conditional inclusion. These are
GridDyn-specific extensions; they are not part of standard XML. Their syntax
and the accepted component properties are implemented by the current reader
and model classes, so older manuals may describe options that have since
changed.

## Scripted actions

Use `<action>` elements at the simulation level to queue GridDyn commands.
The elements run in document order. A single element can contain a
semicolon-separated list.

```xml
<action>set demand::demand_load:p(MW) 30; powerflow; iterate 0.05 0.2</action>
<action>get time(ms) study-readings.txt</action>
<action>save powerflow study-results.csv</action>
```

The executable loads and initializes the case before running its queued
actions. It then runs actions supplied through `--param` followed by files
supplied through `--script`.

To include a script from an XML case, use `<action file="study.gds"/>`
or `<action>action "study.gds"</action>`. Relative include paths resolve from
the XML file that references them. Report and checkpoint paths resolve from
the working directory.

The [command reference](command-interface.md) covers the full grammar,
selectors, script files, initialization, and error handling. To run the
two-bus XML study from a repository checkout, use
`gridDynMain test/test_files/runnerTests/action_study.xml`.
