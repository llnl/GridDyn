# AC state estimation plan

**Status** Draft design. Implementation is deferred.

The first GridDyn estimator would solve a balanced, positive-sequence AC
snapshot with known network topology. It would estimate bus voltage magnitude
and angle from measured voltages, injections, and branch flows. GridDyn would
own the measurement equations and the weighted least-squares (WLS) iteration.
SUNDIALS `SUNLinearSolver` with KLU would factor and solve the sparse linear
system for each step. The initial entry point would accept a read-only network
snapshot and a measurement frame. The result could be inspected or replayed
independently of the simulation.

## Network and measurement inputs

Capture the active bus IDs, branch terminals, status, impedances, shunts, and
transformer taps and phase shifts from the GridDyn model at the frame time.
Use model-scoped identifiers so parallel branches and devices in different
areas resolve unambiguously. Build the connected islands and freeze the
electrical parameters for the duration of the estimate. The initial scope
covers standard AC lines, fixed transformer settings, and fixed shunts.
For unsupported equipment or ambiguous terminal measurements, report the
affected scope explicitly. If closed zero-impedance bus ties are included,
contract the connected nodes before assigning voltage states and preserve
their mapping back to GridDyn buses. Measurements on those ties need their
own flow model because contracting a tie removes its individual flow.

Each measurement carries a sensor ID, quantity, target bus or branch
terminal, sample time, value, unit, standard deviation, and quality status.
The frame carries an estimate time and identifies the matching network
snapshot. The first WLS model uses independent scalar errors with finite,
positive standard deviations. Convert both the value and its standard
deviation to the same internal units. Preserve the source of each value so a
forecast or pseudo-measurement can be identified when those inputs are added.
A missing or invalid sensor reading removes that row from the active frame.

| Quantity                          | Measurement equation                                                                                                                                                                                                                                                 |
| --------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Bus voltage magnitude             | The estimated magnitude at the named bus.                                                                                                                                                                                                                            |
| Bus voltage angle                 | The estimated angle in the measurement reference frame. Wrap the angle residual across the branch cut. Accept absolute PMU angles only with a defined common reference.                                                                                              |
| Bus active and reactive injection | The corresponding component of `V_i conj((Y V)_i)`, positive into the modeled network. Define the meter boundary consistently with the fixed shunts included in `Y`. GridDyn's `busp` field summarizes generation, so injection measurements need their own mapping. |
| Branch active and reactive flow   | The corresponding terminal power, positive into the branch at the selected end. Evaluate the two terminals separately so taps, shunts, and losses appear in the measurement equations.                                                                               |

Use one fixed angle reference per island when all its measurements are
relative. If the island has usable synchronized absolute angle measurements,
retain the angle offset as an estimated degree of freedom. When consuming
relative angles, normalize them to the chosen island reference before solving.
A prior estimate from a compatible snapshot is a useful initial guess. A flat
start should also work for the reference cases, including cases where nominal
load and generation are only approximate.

Reuse the AC branch equations and analytic derivatives where they can be
evaluated at trial voltages. The existing branch code also updates caches
from the simulation state, so the estimator needs an evaluation path that
keeps trial values and caches local to its solve. Keep simulation voltages,
setpoints, tap controls, and event history outside the estimator workspace.
[GridDyn AC branch equations](https://github.com/LLNL/GridDyn/blob/main/src/griddyn/links/AcLine.cpp) ·
[GridDyn measurement fields](../grabber-fields.md)

## Weighted least squares and KLU

Let \f$x\f$ contain the free bus angles and voltage magnitudes, \f$z\f$ the measurements,
and \f$h(x)\f$ the corresponding calculated values. Let \f$R\f$ be the diagonal matrix
of measurement variances. Minimize the squared norm of the whitened residual
\f$b=R^{-1/2}(z-h(x))\f$. At each iteration, evaluate the analytic measurement
Jacobian \f$H=\partial h/\partial x\f$. With diagonal state scaling \f$D\f$, set
\f$A=R^{-1/2}HD\f$ and use SUNDIALS/KLU for the Gauss–Newton update.

\f[
(A^T A)y=A^T b,\qquad \Delta x=Dy.
\f]

1. Assemble the square gain matrix in a sparse `SUNMatrix`. Use
   `SUNLinSolSetup` and `SUNLinSolSolve` with `SUNLinSol_KLU`. Keep matrix,
   vector, and factorization state in the estimator workspace and reuse the
   repository's existing SUNDIALS/KLU configuration. The first implementation
   would be available in KLU-enabled builds.
2. Reuse symbolic analysis while the matrix sparsity pattern is identical.
   Update numerical factors when the matrix values change. Recheck dimensions,
   sparsity, and reference-angle layout after topology or measurement changes.
   Request a fresh factorization when the matrix pattern changes or the
   cached factors become unreliable.
3. Use a step reduction when a full update increases the objective or would
   leave the valid voltage domain. Check a scaled state step and the gradient
   of the objective for convergence. Record factorization failures, a stalled
   step search, and iteration exhaustion as separate outcomes.

GridDyn already uses `SUNLinSol_KLU` and checks for singular factorization
failures in its KINSOL adapter. Those linear solver practices apply directly
here. The snapshot WLS iteration would call the linear solver directly so it
can evaluate trial measurements and manage convergence and observability.
The older design note's KINSOL approach would solve the stationarity equation
\f$H^T R^{-1}(z-h(x))=0\f$. If that approach is tried later, put the measurement
weights in the equation and verify the resulting objective and residuals.
[GridDyn KINSOL adapter](https://github.com/LLNL/GridDyn/blob/main/src/griddyn/solvers/KinsolInterface.cpp) ·
[SUNDIALS KLU module](https://sundials.readthedocs.io/en/latest/sunlinsol/SUNLinSol_links.html#the-sunlinsol-klu-module)

The gain matrix squares the condition number of the scaled, whitened
Jacobian. If it loses accuracy in representative observable cases, evaluate
the larger sparse system below with the same SUNDIALS/KLU backend. Here \f$u\f$
is the residual of the linearized measurement fit. Compare accuracy, fill,
memory, and solve time before selecting this formulation for a production
path. Keep the same observability checks for either formulation.
[Numerical conditioning of the normal equations](https://ocw.mit.edu/courses/18-335j-introduction-to-numerical-methods-spring-2019/pages/week-4/)

\f[
\begin{bmatrix} I & A \\ A^T & 0 \end{bmatrix}
\begin{bmatrix} u \\ y \end{bmatrix}
= \begin{bmatrix} b \\ 0 \end{bmatrix}.
\f]

## Observability and result quality

Evaluate observability for each connected island after selecting its angle
reference and filtering the measurement frame. Check for missing state
coverage and structural rank deficiencies in the measurement Jacobian. A
structurally full-rank pattern can still contain numerically dependent rows.
Use the unregularized solve and its singularity and conditioning diagnostics
to flag those cases. Validate that classification against a rank-revealing
reference on small cases. Apply any damping or regularization after checking
observability so it cannot supply missing measurement information silently.

Return estimates for successful islands with the reference frame, sample time,
iteration count, weighted objective, and per-measurement residuals in both
measurement units and standard deviations. Preserve distinct statuses for
unobservable, ill-conditioned, invalid input, and nonconverged islands. Report
poor measurement fit separately from solver convergence. If a previous
estimate is retained for a consumer, keep its original timestamp and mark
its age explicitly.

Add statistical bad-data checks after the baseline WLS path is validated.
Use a chi-squared test only for the applicable WLS noise model and positive
residual degrees of freedom. Report which measurement is suspect before adding
automatic removal. Ranking normalized residuals for outlier detection should
account for measurement leverage. Any proposed removal requires another
observability check.
Evaluate robust LAV on the same fixtures as a separate estimation mode that
can reuse the sparse linear backend with updated measurement weights.
[ANDES state-estimation diagnostics](https://docs.andes.app/en/stable/tutorials/12-state-estimation.html)

## Validation cases

| Case                                                | Expected evidence                                                                                                                                                                                                                         |
| --------------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Two-bus AC network                                  | Hand-check both terminal flows and net injections with nonunity tap, phase shift, and shunts. Compare analytic Jacobian rows with central differences away from angle wrap points.                                                        |
| IEEE 14-bus, noiseless and noisy                    | Recover the noiseless operating point and check the noisy estimate against independent ANDES or pandapower results. Freeze measurement values, units, angle conventions, and topology with the reference. Test flat and warm starts.      |
| IEEE 14-bus, insufficient or duplicate measurements | Report an unobservable system even when the number of rows exceeds the number of states. Exercise near-dependent measurements and a wide range of measurement weights to test the conditioning diagnostics.                               |
| Line outage, tap change, and island split           | Use the correct topology for every frame and verify the KLU workspace is rebuilt as needed. Solve an observable island even when another island lacks measurements. Compare incremental operation with a fresh workspace.                 |
| Bad voltage reading                                 | Reproduce a deterministic outlier on the same measurement frame used for WLS and any later robust estimator. Check estimate error and diagnostics for both clean and contaminated data.                                                   |
| Larger synthetic AC case                            | Measure assembly time, KLU factorization and solve time, Jacobian and factor nonzeros, and memory. Include both repeated frames with fixed topology and a topology change. Use the results to select convergence and performance targets. |

In an exploratory ANDES v2.0.0 IEEE 14-bus run, 85 scalar measurements
included voltage magnitude at every bus, angle at buses 2, 6, and 9, P/Q
injection at every bus, and P/Q flow at the from end of each branch. The
standard deviations were 0.01 pu for voltage magnitude, 0.01 rad for angle,
0.02 pu for active power, and 0.03 pu for reactive power. Across Gaussian
noise seeds 0–19, WLS and LAV converged from a flat start in all runs. The
error below is the median across runs of the largest bus voltage magnitude
error. The outlier adds 20 standard deviations to the first voltage reading.

| Measurements                        | WLS error (pu) | LAV error (pu) | Median iterations, WLS / LAV |
| ----------------------------------- | -------------: | -------------: | ---------------------------: |
| Gaussian noise                      |       0.005304 |       0.007747 |                     3 / 18.5 |
| Same noise with one voltage outlier |       0.027822 |       0.007769 |                     3 / 18.5 |

Two copies of the 14 voltage magnitude measurements and one angle measurement
gave 29 rows for 28 states, with numerical rank 15. Both exploratory checks
used the ANDES measurement evaluator and one topology. Use them to design
fixtures, then capture independent reference values for GridDyn's own tests.

## Implementation sequence when resumed

1. **Snapshot and measurement equations.** Agree on meter conventions,
   supported topology, angle references, and input diagnostics. Verify
   measurement predictions and analytic derivatives on small networks.
2. **Sparse WLS and observability.** Add the SUNDIALS/KLU solve and the
   per-island result. Pass the noiseless, noisy, unobservable, and topology
   change cases. Check numerical conditioning and memory on a larger case.
3. **Measurement replay and quality checks.** Provide an offline entry point
   that feeds the same measurement frames into the estimator. Compare with
   ANDES and pandapower and add a bad-data report. Use the outlier cases to
   decide whether to include LAV.
4. **HELICS peer.** Feed timestamped measurements and topology updates to the
   same estimator at grants. Align samples to the estimate time and topology,
   and report missing or stale channels. Publish estimates and quality for
   downstream consumers. Verify that an identical frame yields the same
   result in replay and in the federation.

Defer exact zero-injection constraints, correlated measurement errors,
unbalanced three-phase estimation, and dynamic estimation of generator and
controller states until there is a case that needs each capability. For the
first federated case, use GridDyn's existing HELICS exchange and publish the
simulated truth on separate channels for evaluation. The estimator consumes
only its measurement and topology inputs.
[GridDyn HELICS configuration](https://griddyn.readthedocs.io/en/latest/building.html#build-and-run-with-helics)
