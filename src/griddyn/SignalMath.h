/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#pragma once

#include <array>
#include <cstddef>

namespace griddyn::signal_math {

/** Scalar value and its first derivatives with respect to solver states and inputs. */
template<std::size_t States, std::size_t Inputs, std::size_t Algebraic = 0>
struct Signal {
    double value = 0.0;  //!< Current scalar signal value.
    std::array<double, States> state{};  //!< Gradient with respect to differential state variables.
    std::array<double, Inputs> input{};  //!< Gradient with respect to input signals.
    std::array<double, Algebraic> algebraic{};  //!< Gradient with respect to algebraic variables.

    /// Construct a constant with zero derivatives.
    static Signal constant(double value) { return {.value = value}; }

    /// Construct a state variable with unit derivative at the supplied state index.
    static Signal stateVariable(double value, std::size_t index)
    {
        auto result = constant(value);
        result.state[index] = 1.0;
        return result;
    }

    /// Construct an input variable with unit derivative at the supplied input index.
    static Signal inputVariable(double value, std::size_t index)
    {
        auto result = constant(value);
        result.input[index] = 1.0;
        return result;
    }
};

template<class Operation, class Gradient, class... Gradients>
Gradient transformGradient(Operation operation, const Gradient& first, const Gradients&... others)
{
    Gradient result{};
    for (std::size_t index = 0; index < result.size(); ++index) {
        result[index] = operation(first[index], others[index]...);
    }
    return result;
}

template<class Operation, class SignalType, class... Signals>
SignalType transformGradients(double value,
                              Operation operation,
                              const SignalType& first,
                              const Signals&... others)
{
    return {value,
            transformGradient(operation, first.state, others.state...),
            transformGradient(operation, first.input, others.input...),
            transformGradient(operation, first.algebraic, others.algebraic...)};
}

template<class SignalType>
SignalType addSignals(const SignalType& left, const SignalType& right)
{
    return transformGradients(
        left.value + right.value, [](double a, double b) { return a + b; }, left, right);
}

template<class SignalType>
SignalType applyFunction(const SignalType& signal, double value, double derivative)
{
    return transformGradients(
        value, [derivative](double slope) { return derivative * slope; }, signal);
}

template<class SignalType>
SignalType scaleSignal(const SignalType& signal, double factor)
{
    return applyFunction(signal, factor * signal.value, factor);
}

template<class SignalType>
SignalType subtractSignals(const SignalType& left, const SignalType& right)
{
    return addSignals(left, scaleSignal(right, -1.0));
}

template<class SignalType>
SignalType multiplySignals(const SignalType& left, const SignalType& right)
{
    return transformGradients(
        left.value * right.value,
        [&](double a, double b) { return (a * right.value) + (left.value * b); },
        left,
        right);
}

template<std::size_t S, std::size_t I, std::size_t A>
Signal<S, I, A> operator+(const Signal<S, I, A>& left, const Signal<S, I, A>& right)
{
    return addSignals(left, right);
}

template<std::size_t S, std::size_t I, std::size_t A>
Signal<S, I, A> operator-(const Signal<S, I, A>& left, const Signal<S, I, A>& right)
{
    return subtractSignals(left, right);
}

template<std::size_t S, std::size_t I, std::size_t A>
Signal<S, I, A> operator*(double factor, const Signal<S, I, A>& signal)
{
    return scaleSignal(signal, factor);
}

}  // namespace griddyn::signal_math
