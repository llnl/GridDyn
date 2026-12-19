# Shared controller signal math

[SignalMath.h](https://github.com/LLNL/GridDyn/blob/main/src/griddyn/SignalMath.h) supplies scalar values and
analytic first derivatives for controller equations. Governor, exciter, and
excitation-limiter helpers use this common representation. It complements
[control signal routing](control-signal-routing.md): routing resolves model
inputs and solver locations, while signal math propagates derivatives inside
the model's equations.

## Values and local derivatives

`griddyn::signal_math::Signal<States, Inputs, Algebraic>` has four fields:

| Field       | Meaning                                                     |
| ----------- | ----------------------------------------------------------- |
| `value`     | Scalar signal value.                                        |
| `state`     | Derivatives with respect to local differential-state slots. |
| `input`     | Derivatives with respect to model-input slots.              |
| `algebraic` | Optional derivatives with respect to local algebraic slots. |

The arrays have compile-time sizes and start at zero. `Algebraic` defaults to
zero. `constant(value)` leaves every derivative zero; `stateVariable(value,
index)` and `inputVariable(value, index)` seed a unit derivative in their
respective arrays. These indices are local slots, not global solver offsets.

The governor alias `GovernorSignal<N>` uses `Signal<N, 3>`. The exciter alias
`ExciterSignal<N, A>` uses `Signal<N, exciterInputCount, A>` and defaults to
one algebraic slot. Exciter helpers provide an `algebraicSignal` constructor
when that slot is needed. Limiter signals use `excitationLimiterInputCount`
inputs. See [GovernorSignalHelper.h](https://github.com/LLNL/GridDyn/blob/main/src/griddyn/governors/GovernorSignalHelper.h),
[ExciterSignalHelper.h](https://github.com/LLNL/GridDyn/blob/main/src/griddyn/exciters/ExciterSignalHelper.h), and
[LimiterDynamics.h](https://github.com/LLNL/GridDyn/blob/main/src/griddyn/limiters/LimiterDynamics.h).

## Equation operations

Addition, subtraction, and scalar multiplication have operators. Named
helpers include `addSignals`, `subtractSignals`, `scaleSignal`,
`multiplySignals`, and `applyFunction`. They propagate all three derivative
arrays. `applyFunction(signal, value, derivative)` takes the already evaluated
function value and its derivative with respect to that signal.

For example, a state multiplied by speed error uses the product rule:

```cpp
using Signal = griddyn::signal_math::Signal<2, 1>;
const auto power = Signal::stateVariable(0.6, 0);
const auto speed = Signal::inputVariable(1.0, 0);
const auto error = Signal::constant(1.0) - speed;
const auto response = griddyn::signal_math::multiplySignals(power, error);
// response.value == 0; response.state[0] == 0; response.input[0] == -0.6.
```

`transformGradient` and `transformGradients` support operations with custom
derivative rules. Division guards, saturation, deadbands, zero-time bypasses,
and limit selection remain in the model or family helper because their
boundary behavior is model-specific.

## Solver and retained-state boundaries

During Jacobian assembly, the model translates local derivatives into active
solver columns and input locations. A differential-only callback may read
paired algebraic values without adding algebraic columns to its Jacobian.
Likewise, algebraic-only assembly omits differential columns. Keep values and
derivatives consistent with the selected solver mode.

Signal evaluation is pure: it does not update retained controller history.
Backlash output, limiter direction, initialization offsets, and hydraulic
closed/open mode belong to the model. Declare independently retained history
with `localState`, update it at accepted initialization/root/step boundaries,
and preserve it when restoring the model's retained state. See
[model declarations](model-parameters.md) and the
[WSIEG1/WEHGOV examples](wsieg1-wehgov-esac8b-models.md).

## Migrating controller code

The shared representation replaces the older governor field names:

| Previous governor field | Shared field |
| ----------------------- | ------------ |
| `mValue`                | `value`      |
| `mStateGradient`        | `state`      |
| `mInputGradient`        | `input`      |

Keep family evaluation containers such as `mRate` and `mOutput`; those names
are separate from the scalar signal members. Update every value and gradient
access in equations, Jacobians, limiter roots, and explicit integration when
adopting a helper alias.

Include the standard-library headers used directly by each file. Import
governor and exciter equation helpers with specific declarations such as
`using detail::constant;` and `using detail::constantSignal;` to satisfy the
repository's namespace lint rule.

Use descriptive local names and explicit arithmetic grouping in scalar
equations. When expanding nested selectors into branches, preserve their
comparison operators: equality determines the active derivative branch.
Regression fixtures should declare variables separately and initialize
checkpoint fields by name so their retained-state expectations remain clear.

Use consistent index types for loop bounds. `GovernorBlockDynamics` uses
`index_t` dimensions for solver-index loops and converts its input count only
after bounding it to three. For container-size loops, use `std::size_t` or a
safe bounded conversion. Clang treats signed/unsigned comparisons as errors
when the CI build enables `-Werror`.

Validation should include compilation through the model factories, analytic
Jacobian checks away from nondifferentiable boundaries, retained-history
checks for trial evaluations, and coupled implicit/explicit model behavior.
The WSIEG1/WEHGOV merge fix passed strict local Clang 22 syntax checks and the
native Debug build; 181 governor/exciter tests and all 12 controller-reader
tests passed. This evidence does not establish vendor trajectory parity.
