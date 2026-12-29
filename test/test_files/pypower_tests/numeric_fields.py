# Copyright (c) 2026, Lawrence Livermore National Security
# See the top-level NOTICE for additional details. All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause

"""Exercise literal identifiers and the legacy prefix and default rules."""

from numpy import array

DEFAULT = 0


def numeric_fields():
    ppc = {"version": "2"}
    ppc["baseMVA"] = +1.25e2 * 1
    ppc["bus"] = array(
        [
            [+1, 3, 0, 0, 0, 0, 1, 1.0, 0, 230, 1, 1.1, 0.9],
            [2e0, 1, 12.5 * 1, DEFAULT, 0, 0, 1, 0.99, 0, 230, 1, 1.1, 0.9],
            [3 * 1, 1, 0, 0, 0, 0, 1, 1.0, 0, 230, 1, 1.1, 0.9],
        ]
    )
    ppc["branch"] = array(
        [
            [1, 2.0, 0.012 * 1, 0.1, 0, 0, 0, 0, 0, 0, 1, 0, 0],
            [1, 2 * 1, 0.015, 0.1, 0, 0, 0, 0, 0, 0, 1, 0, 0],
        ]
    )
    return ppc
