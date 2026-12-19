# SHAFT5 torsional shaft

`Shaft5` implements the [ANDES v2.0.0 SHAFT5 model](https://docs.andes.app/en/v2.0.0/reference/models/DynShaft.html#shaft5)
for synchronous generators. The five masses are the high-pressure turbine (HP),
intermediate-pressure turbine (IP), low-pressure turbine (LP), generator rotor,
and exciter rotor (EX), in that order. GridDyn adds four angle and speed pairs
and uses the machine's existing rotor angle, speed, inertia, and damping for the
fifth mass.

## Configuration

Add a `shaft` element to a dynamic generator with a synchronous machine model
that has rotor states, such as `genrou`. A generator loaded from RAW and DYR
files can also accept the shaft as an [XML import fragment](https://github.com/LLNL/GridDyn/blob/main/test/test_files/comparison_tests/ieee14_shaft5.xml)
before dynamic initialization.

```xml
<generator name="gen1">
  <genmodel type="genrou"/>
  <governor type="tgov1"/>
  <shaft type="shaft5" d34="0.07" d45="0.08"/>
</generator>
```

All parameters use the generator's machine base. Parameter names are
case-insensitive. Inertias are `2H` in seconds. Inertias and stiffnesses must
be finite and positive, and damping values must be finite.

| Parameters                 | Defaults in order            | Meaning                                                        |
| -------------------------- | ---------------------------- | -------------------------------------------------------------- |
| `mhp`, `mip`, `mlp`, `mex` | 0.092, 0.156, 0.858, 0.068   | Turbine and exciter inertia                                    |
| `khp`, `kip`, `klp`, `kex` | 19.303, 34.929, 52.038, 1.55 | Stiffness of the HP–IP, IP–LP, LP–rotor, and rotor–EX sections |
| `dhp`, `dip`, `dlp`, `dex` | 0                            | Damping of each added mass relative to nominal speed           |
| `d12`, `d23`, `d34`, `d45` | 0                            | Damping across each of the four sections in shaft order        |

Native ANDES JSON attachment remains open.

## Mechanical coupling

The governor or configured mechanical source drives the HP mass. For each
shaft section, the transmitted torque is the stiffness times the angle
difference in radians plus the section damping times the per-unit speed
difference. LP and EX apply their reaction torques to the generator rotor. The
governor continues to sense generator rotor speed. Each added angle evolves at
the nominal angular frequency times its per-unit speed deviation.

Initialization sets all speeds to the generator's initial rotor speed. It
preloads the HP–IP, IP–LP, and LP–rotor sections with the initial machine
torque and aligns EX with the generator rotor. This gives the machine its
initial mechanical torque without a startup torsional transient.

The shaft exposes `hp_angle`, `ip_angle`, `lp_angle`, and `ex_angle` in radians
and `hp_speed`, `ip_speed`, `lp_speed`, and `ex_speed` in per unit.
`rotor_torque` is the computed mechanical torque supplied to the machine in
per unit.

## Validation

`GeneratorComponentTests` checks the equilibrium twist, torque balance, and
invalid parameters. `ModelComparisonTests` compares the eight shaft states and
the generator rotor angle and speed with ANDES in DAE and partitioned runs of
the IEEE 14-bus case. The fault at bus 9 lasts from 1.0 to 1.1 s. Both modes
check the analytic Jacobian and verify that bus 9 voltage recovers after
clearing. A separate IEEE 14-bus configuration with a governor setpoint step
compares GridDyn's DAE and partitioned shaft and rotor trajectories.

The C++ comparison reads the checked-in trajectory. To regenerate it, use a
Python environment with the frozen ANDES checkout's dependencies, then run from
the GridDyn root.

```text
python test/reference/generate_andes_shaft5_reference.py --andes-root ../andes
```
