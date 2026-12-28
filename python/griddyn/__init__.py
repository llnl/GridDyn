# Copyright (c) 2026, Lawrence Livermore National Security
# See the top-level NOTICE for additional details. All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause

"""Python interface for GridDyn."""

from ._core import (
    Area,
    AreaCollection,
    Bus,
    BusCollection,
    ExecutionError,
    FileLoadError,
    Generator,
    GeneratorCollection,
    GridDynError,
    InvalidObjectError,
    InvalidParameterError,
    Link,
    LinkCollection,
    Load,
    LoadCollection,
    Model,
    Optimization,
    PowerFlowRoutine,
    Recorder,
    RecorderCollection,
    Relay,
    RelayCollection,
    Sensor,
    SensorCollection,
    Simulation,
    SolveError,
    TimeDomainRoutine,
    __doc__,
    __version__,
)


def load(path, *, format="", name="", type="default"):
    """Load a GridDyn simulation file."""
    return Simulation.from_file(path, format=format, name=name, type=type)


__all__ = [
    "Area",
    "AreaCollection",
    "Bus",
    "BusCollection",
    "ExecutionError",
    "FileLoadError",
    "Generator",
    "GeneratorCollection",
    "GridDynError",
    "InvalidObjectError",
    "InvalidParameterError",
    "Link",
    "LinkCollection",
    "Load",
    "LoadCollection",
    "Model",
    "Optimization",
    "PowerFlowRoutine",
    "Recorder",
    "RecorderCollection",
    "Relay",
    "RelayCollection",
    "Sensor",
    "SensorCollection",
    "Simulation",
    "SolveError",
    "TimeDomainRoutine",
    "load",
]
