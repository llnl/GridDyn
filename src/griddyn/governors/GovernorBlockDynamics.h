/* Copyright (c) 2014-2026, Lawrence Livermore National Security
 * SPDX-License-Identifier: BSD-3-Clause */
#pragma once
#include "GovernorSignalHelper.h"
#include "core/CoreExceptions.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <limits>
#include <string>
#include <utility>
#include <vector>

namespace griddyn::governors::detail {
/** Monotone piecewise-linear curve; identical padding points are harmless. */
class GovernorCurve {
    std::vector<std::pair<double, double>> points;

  public:
    /// Configure and validate the monotone piecewise-linear governor curve.
    template<std::size_t N>
    void configure(const std::array<double, N>& x,
                   const std::array<double, N>& y,
                   bool allowZeroPadding = false)
    {
        points.clear();
        std::size_t active = N;
        if (allowZeroPadding) {
            while (active > 2 && x[active - 1] == 0.0 && y[active - 1] == 0.0) {
                --active;
            }
        }
        for (std::size_t i = 0; i < active; ++i) {
            if (!std::isfinite(x[i]) || !std::isfinite(y[i])) {
                throw InvalidParameterValue("governor curve points must be finite");
            }
            if (!points.empty() && x[i] == points.back().first && y[i] == points.back().second) {
                continue;
            }
            if (!points.empty() && (x[i] <= points.back().first || y[i] < points.back().second)) {
                throw InvalidParameterValue(
                    "governor curve requires increasing inputs and nondecreasing outputs");
            }
            points.emplace_back(x[i], y[i]);
        }
        if (points.size() < 2 || points.front().second == points.back().second) {
            throw InvalidParameterValue("governor curve requires two distinct increasing points");
        }
    }
    /// Evaluate the curve and return its value and slope.
    std::pair<double, double> evaluate(double x) const
    {
        auto upper =
            std::upper_bound(points.begin(), points.end(), x, [](double value, const auto& point) {
                return value < point.first;
            });
        const auto i = upper == points.begin() ? 0U :
            upper == points.end()              ? points.size() - 2 :
                                                 static_cast<std::size_t>(upper - points.begin() - 1);
        const auto [x0, y0] = points[i];
        const auto [x1, y1] = points[i + 1];
        const double slope = (y1 - y0) / (x1 - x0);
        return {y0 + slope * (x - x0), slope};
    }
    /// Invert the curve to obtain the input for a given output.
    double inverse(double y) const
    {
        std::size_t i = 0;
        while (i + 2 < points.size() &&
               (points[i + 1].second < y || points[i + 1].second == points[i].second)) {
            ++i;
        }
        if (points[i + 1].second == points[i].second) {
            while (i > 0 && points[i + 1].second == points[i].second) {
                --i;
            }
        }
        return points[i].first +
            (y - points[i].second) * (points[i + 1].first - points[i].first) /
            (points[i + 1].second - points[i].second);
    }
    /// Apply the curve to a signal and propagate its sensitivities.
    template<std::size_t N>
    GovernorSignal<N> apply(const GovernorSignal<N>& x) const
    {
        const auto [value, slope] = evaluate(x.value);
        return constant<N>(value - slope * x.value) + slope * x;
    }
};
template<std::size_t N>
GovernorSignal<N> product(const GovernorSignal<N>& a, const GovernorSignal<N>& b)
{
    auto result = constant<N>(a.value * b.value);
    for (std::size_t i = 0; i < N; ++i) {
        result.state[i] = a.state[i] * b.value + b.state[i] * a.value;
    }
    for (std::size_t i = 0; i < 3; ++i) {
        result.input[i] = a.input[i] * b.value + b.input[i] * a.value;
    }
    return result;
}
template<std::size_t N>
GovernorSignal<N> quotient(const GovernorSignal<N>& a, const GovernorSignal<N>& b)
{
    if (b.value <= 1e-8) {
        throw InvalidParameterValue("hydro governor requires positive gate flow");
    }
    auto result = constant<N>(a.value / b.value);
    for (std::size_t i = 0; i < N; ++i) {
        result.state[i] = (a.state[i] - result.value * b.state[i]) / b.value;
    }
    for (std::size_t i = 0; i < 3; ++i) {
        result.input[i] = (a.input[i] - result.value * b.input[i]) / b.value;
    }
    return result;
}
/// Outputs, state rates, and active state bounds of a governor block evaluation.
template<index_t N, index_t O>
struct GovernorBlockEvaluation {
    /// Mechanical power outputs and sensitivities.
    std::array<GovernorSignal<N>, O> mOutput{};
    /// State derivatives and sensitivities.
    std::array<GovernorSignal<N>, N> mRate{};
    std::array<double, N> mLower{},  //!< Lower state bounds.
        mUpper{};  //!< Upper state bounds.
    GovernorBlockEvaluation()
    {
        mLower.fill(-std::numeric_limits<double>::infinity());
        mUpper.fill(std::numeric_limits<double>::infinity());
    }
};
/** Common DAE, analytic Jacobian, limiter roots and RK4 for governor diagrams. */
template<index_t N, index_t O = 1>
class GovernorBlockDynamics: public Governor {
  public:
    /// Construct a governor model with the supplied object name.
    explicit GovernorBlockDynamics(const std::string& name): Governor(name)
    {
        m_inputSize = 3;
        m_outputSize = O;
        opFlags.set(IGNORE_DEADBAND);
        opFlags.set(IGNORE_FILTER);
        opFlags.set(IGNORE_THROTTLE);
        auto& local = offsets.local().local;
        local.algSize = O;
        local.diffSize = N;
        local.algRoots = N;
        local.jacSize = (N + O) * (N + O + 3);
    }
    void residual(const IOdata& inputs,
                  const StateData& data,
                  double out[],
                  const SolverMode& mode) override
    {
        const auto loc = offsets.getLocations(data, out, mode, this);
        const auto result = constrained(inputs, loc.diffStateLoc);
        if (hasAlgebraic(mode)) {
            for (index_t i = 0; i < O; ++i) {
                loc.destLoc[i] = result.mOutput[i].value - loc.algStateLoc[i];
            }
        }
        if (hasDifferential(mode)) {
            for (index_t i = 0; i < N; ++i) {
                loc.destDiffLoc[i] = result.mRate[i].value - loc.dstateLoc[i];
            }
        }
    }
    void derivative(const IOdata& inputs,
                    const StateData& data,
                    double out[],
                    const SolverMode& mode) override
    {
        if (!hasDifferential(mode)) {
            return;
        }
        const auto loc = offsets.getLocations(data, out, mode, this);
        const auto result = constrained(inputs, loc.diffStateLoc);
        for (index_t i = 0; i < N; ++i) {
            loc.destDiffLoc[i] = result.mRate[i].value;
        }
    }
    void algebraicUpdate(const IOdata& inputs,
                         const StateData& data,
                         double out[],
                         const SolverMode& mode,
                         double) override
    {
        if (!hasAlgebraic(mode)) {
            return;
        }
        const auto loc = offsets.getLocations(data, out, mode, this);
        const auto result = evaluateBlocks(inputs, loc.diffStateLoc);
        for (index_t i = 0; i < O; ++i) {
            loc.destLoc[i] = result.mOutput[i].value;
        }
    }
    void jacobianElements(const IOdata& inputs,
                          const StateData& data,
                          MatrixData<double>& matrix,
                          const IOlocs& inputLocs,
                          const SolverMode& mode) override
    {
        const auto loc = offsets.getLocations(data, mode, this);
        const auto result = constrained(inputs, loc.diffStateLoc);
        const auto write = [&](index_t row, const GovernorSignal<N>& signal) {
            if (!isAlgebraicOnly(mode)) {
                for (index_t col = 0; col < N; ++col) {
                    if (signal.state[col] != 0.0) {
                        matrix.assign(row, loc.diffOffset + col, signal.state[col]);
                    }
                }
            }
            const auto inputCount =
                static_cast<index_t>(std::min<std::size_t>(3, inputLocs.size()));
            for (index_t col = 0; col < inputCount; ++col) {
                if (signal.input[col] != 0.0) {
                    matrix.assignCheckCol(row, inputLocs[col], signal.input[col]);
                }
            }
        };
        if (hasAlgebraic(mode)) {
            for (index_t i = 0; i < O; ++i) {
                write(loc.algOffset + i, result.mOutput[i]);
                matrix.assign(loc.algOffset + i, loc.algOffset + i, -1.0);
            }
        }
        if (hasDifferential(mode)) {
            for (index_t i = 0; i < N; ++i) {
                write(loc.diffOffset + i, result.mRate[i]);
                matrix.assign(loc.diffOffset + i, loc.diffOffset + i, -data.cj);
            }
        }
    }
    void rootTest(const IOdata& inputs,
                  const StateData& data,
                  double roots[],
                  const SolverMode& mode) override
    {
        const auto loc = offsets.getLocations(data, mode, this);
        const auto result = evaluateBlocks(inputs, loc.diffStateLoc);
        const auto root = offsets.getRootOffset(mode);
        if (root == kNullLocation) {
            return;
        }
        for (index_t i = 0; i < N; ++i) {
            roots[root + i] = directions[i] != 0 ?
                directions[i] * result.mRate[i].value + 1e-8 :
                std::min(loc.diffStateLoc[i] - result.mLower[i],
                         result.mUpper[i] - loc.diffStateLoc[i]) +
                    1e-8;
            if (!std::isfinite(roots[root + i])) {
                roots[root + i] = 1.0;
            }
        }
    }
    void rootTrigger(CoreTime,
                     const IOdata& inputs,
                     const std::vector<int>&,
                     const SolverMode& mode) override
    {
        rootCheck(inputs, emptyStateData, mode, CheckLevel::FULL_CHECK);
    }
    ChangeCode rootCheck(const IOdata& inputs,
                         const StateData& data,
                         const SolverMode& mode,
                         CheckLevel) override
    {
        const auto loc = offsets.getLocations(data, mode, this);
        const auto result = evaluateBlocks(inputs, loc.diffStateLoc);
        bool changed = false;
        for (index_t i = 0; i < N; ++i) {
            const auto previous = directions[i];
            const auto rate = result.mRate[i].value;
            if ((previous > 0 && (rate < -1e-8 || loc.diffStateLoc[i] < result.mUpper[i] - 1e-8)) ||
                (previous < 0 && (rate > 1e-8 || loc.diffStateLoc[i] > result.mLower[i] + 1e-8))) {
                directions[i] = 0;
            } else if (previous == 0) {
                if (loc.diffStateLoc[i] >= result.mUpper[i] && rate >= 0.0) {
                    directions[i] = 1;
                } else if (loc.diffStateLoc[i] <= result.mLower[i] && rate <= 0.0) {
                    directions[i] = -1;
                }
            }
            if (directions[i] != 0) {
                m_state[O + i] =
                    std::clamp(loc.diffStateLoc[i], result.mLower[i], result.mUpper[i]);
            }
            changed |= previous != directions[i];
        }
        if (changed) {
            alert(this, JAC_COUNT_CHANGE);
        }
        return changed ? ChangeCode::JACOBIAN_CHANGE : ChangeCode::NO_CHANGE;
    }
    void timestep(CoreTime time, const IOdata& inputs, const SolverMode&) override
    {
        const double elapsed = time - prevTime;
        if (!std::isfinite(elapsed) || elapsed < 0.0) {
            throw InvalidParameterValue("governor timestep must advance time");
        }
        double* states = m_state.data() + O;
        const auto count = std::max<std::size_t>(1,
                                                 static_cast<std::size_t>(
                                                     std::ceil(elapsed / explicitStepLimit())));
        const double step = elapsed / static_cast<double>(count);
        for (std::size_t i = 0; i < count; ++i) {
            rootCheck(inputs, emptyStateData, cLocalSolverMode, CheckLevel::FULL_CHECK);
            advanceStates(inputs, states, step);
            const auto result = evaluateBlocks(inputs, states);
            for (index_t j = 0; j < N; ++j) {
                states[j] = std::clamp(states[j], result.mLower[j], result.mUpper[j]);
            }
            rootCheck(inputs, emptyStateData, cLocalSolverMode, CheckLevel::FULL_CHECK);
        }
        rootCheck(inputs, emptyStateData, cLocalSolverMode, CheckLevel::FULL_CHECK);
        const auto result = evaluateBlocks(inputs, states);
        for (index_t i = 0; i < O; ++i) {
            m_state[i] = result.mOutput[i].value;
        }
        prevTime = time;
    }

  protected:
    /// Governor signal with state and input sensitivities.
    using Signal = GovernorSignal<N>;
    /// Evaluation result for the governor block diagram.
    using Evaluation = GovernorBlockEvaluation<N, O>;
    /// Evaluate the governor outputs, state rates, and bounds.
    virtual Evaluation evaluateBlocks(const IOdata& inputs, const double states[]) const = 0;
    /// Return the maximum explicit integration step.
    virtual double explicitStepLimit() const = 0;
    /// Advance the governor states by the supplied explicit integration step.
    virtual void advanceStates(const IOdata& inputs, double states[], double step) const
    {
        advance<N>(states, N, step, explicitStepLimit(), [&](const double* trial) {
            const auto result = evaluateBlocks(inputs, trial);
            GovernorEvaluation<N> rate;
            for (index_t j = 0; j < N; ++j) {
                rate.mRate[j] = ((trial[j] >= result.mUpper[j] && result.mRate[j].value > 0.0) ||
                                 (trial[j] <= result.mLower[j] && result.mRate[j].value < 0.0)) ?
                    constant<N>(0.0) :
                    result.mRate[j];
            }
            return rate;
        });
    }
    /// Allocate solver states and initialize the block dynamics.
    void initializeBlocks(CoreTime time, std::uint32_t flags)
    {
        setInitialLimitPolicy(flags);
        directions.fill(0);
        prevTime = time;
    }
    /// Complete initialization using the supplied inputs and output targets.
    void finishInitialization(const IOdata& inputs, IOdata& fields)
    {
        const auto result = evaluateBlocks(inputs, m_state.data() + O);
        for (double value : m_state) {
            if (!std::isfinite(value)) {
                throw InvalidParameterValue("nonfinite governor initial state");
            }
        }
        for (const auto& rate : result.mRate) {
            if (!std::isfinite(rate.value)) {
                throw InvalidParameterValue("nonfinite governor initial rate");
            }
        }
        for (index_t i = 0; i < O; ++i) {
            m_state[i] = result.mOutput[i].value;
        }
        rootCheck(inputs, emptyStateData, cLocalSolverMode, CheckLevel::FULL_CHECK);
        std::fill(m_dstate_dt.begin(), m_dstate_dt.end(), 0.0);
        fields = {Pset, Pset};
    }
    /// Compute an explicit integration step limit from the model time constants.
    static double stepLimit(std::initializer_list<double> times)
    {
        double step = 0.02;
        for (double time : times) {
            if (time > 0) {
                step = std::min(step, 0.2 * time);
            }
        }
        return step;
    }

  private:
    std::array<int, N> directions{};
    Evaluation constrained(const IOdata& inputs, const double states[]) const
    {
        auto result = evaluateBlocks(inputs, states);
        for (index_t i = 0; i < N; ++i) {
            if (directions[i] != 0) {
                result.mRate[i] = constant<N>(0.0);
            }
        }
        return result;
    }
};
}  // namespace griddyn::governors::detail
