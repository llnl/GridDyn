# Copyright (c) 2026, Lawrence Livermore National Security
# See the top-level NOTICE for additional details. All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause

"""Paths to input files shipped with the examples."""

from pathlib import Path


DATA_DIR = Path(__file__).parent / "data"


def example_file(name: str) -> Path:
    """Return the path to an example network file."""
    return DATA_DIR / name
