# Copyright (c) 2026, Lawrence Livermore National Security
# See the top-level NOTICE for additional details. All rights reserved.
# SPDX-License-Identifier: BSD-3-Clause

"""Refresh the IEEE 14-bus SHAFT5 reference from the frozen ANDES checkout."""

import argparse
import hashlib
import importlib.metadata
import json
from pathlib import Path
import subprocess
import sys


COMMIT = "eda5163c9ee8d19945a1dd5d1771fec5da608c27"
SAMPLE_TIMES = [0.0, 0.99, 1.01, 1.03, 1.06, 1.08, 1.12, 1.16, 1.21, 1.26, 1.35, 1.5, 2.0]
DAMPING = dict(DHP=0.01, DIP=0.02, DLP=0.03, DEX=0.04, D12=0.05, D23=0.06, D34=0.07, D45=0.08)


def main():
    root = Path(__file__).resolve().parents[2]
    fixtures = root / "test/test_files/comparison_tests"
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--andes-root", type=Path, required=True)
    parser.add_argument("--step", type=float, default=0.000125)
    parser.add_argument("--output", type=Path, default=fixtures / "ieee14_shaft5_reference.json")
    args = parser.parse_args()
    if not 0 < args.step <= 0.001:
        parser.error("--step must be positive and at most 0.001 seconds")
    checkout = args.andes_root.resolve()
    commit = subprocess.check_output(
        ["git", "-C", str(checkout), "rev-parse", "HEAD"], text=True
    ).strip()
    if commit != COMMIT:
        parser.error(f"expected ANDES commit {COMMIT}")
    subprocess.run(
        ["git", "-C", str(checkout), "diff", "--exit-code", "HEAD", "--", "andes"],
        check=True,
    )
    sys.path.insert(0, str(checkout))
    sys.dont_write_bytecode = True
    import andes
    import numpy as np

    baseline_path = fixtures / "ieee14_fault_controller_trajectory_reference.json"
    baseline = json.loads(baseline_path.read_text(encoding="utf-8"))
    source = baseline["source"]
    source["commit"] = commit
    source["packages"] = {
        name: importlib.metadata.version(name) for name in ("numpy", "scipy", "sympy", "kvxopt")
    }
    for name, digest in source["input_sha256"].items():
        if hashlib.sha256((fixtures / name).read_bytes()).hexdigest() != digest:
            raise ValueError(f"changed comparison input: {name}")

    event = baseline["event"]
    dyr_files = ("ieee14_genrou.dyr", "ieee14_esst3a.dyr", "ieee14_fault_tgov1_exst1.dyr")
    system = andes.load(
        str(fixtures / "ieee14.raw"),
        setup=False,
        default_config=True,
        no_output=True,
        addfile=[str(fixtures / name) for name in dyr_files],
        pycode_path=str(root / "build/andes-reference-pycode"),
    )
    shaft_bus = 1
    [machine] = [
        idx
        for idx, bus in zip(system.GENROU.idx.v, system.GENROU.bus.v, strict=True)
        if bus == shaft_bus
    ]
    system.add("SHAFT5", dict(syn=machine, **DAMPING))
    system.add(
        "Fault",
        dict(
            bus=event["bus"],
            tf=event["time"][0],
            tc=event["time"][1],
            rf=event["resistance"],
            xf=event["reactance"],
        ),
    )
    system.setup()
    system.PFlow.config.tol = 1e-10
    if not system.PFlow.run():
        raise RuntimeError("ANDES power flow failed")
    final_time = SAMPLE_TIMES[-1]
    tds_config = dict(
        tf=final_time,
        tstep=args.step,
        tol=1e-9,
        fixt=1,
        shrinkt=0,
        honest=1,
        max_iter=50,
        no_tqdm=1,
    )
    for name, value in tds_config.items():
        setattr(system.TDS.config, name, value)
    system.TDS.init()
    system.switch_dict.clear()
    system.store_switch_times(system.exist.tds, eps=1e-6)
    if not system.TDS.run() or system.exit_code or abs(float(system.dae.t) - final_time) > 1e-9:
        raise RuntimeError("ANDES dynamics failed")
    system.dae.ts.unpack()
    times = system.dae.ts.t
    if not np.all(np.diff(times) > 0):
        raise RuntimeError("ANDES trajectory times must be strictly increasing")
    machine_position = system.GENROU.idx2uid(machine)
    shaft_fields = ["dHP", "wHP", "dIP", "wIP", "dLP", "wLP", "dEX", "wEX"]
    columns = [getattr(system.SHAFT5, field).a[0] for field in shaft_fields]
    columns += [system.GENROU.delta.a[machine_position], system.GENROU.omega.a[machine_position]]
    samples = [
        [time, *(float(np.interp(time, times, system.dae.ts.xy[:, col])) for col in columns)]
        for time in SAMPLE_TIMES
    ]
    output = dict(
        source=source,
        event=event,
        shaft_bus=shaft_bus,
        damping=DAMPING,
        tds_step=args.step,
        columns=["time", *shaft_fields, "delta", "omega"],
        samples=samples,
    )
    args.output.write_text(json.dumps(output, indent=2, allow_nan=False) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
