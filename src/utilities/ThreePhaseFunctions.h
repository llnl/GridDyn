/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

/** @file
 *  @brief define some operations related to MatrixData objects
 */
#include <complex>
#include <type_traits>
#include <vector>

// simple template class for selecting the an appropriate value based on Phase
/// Select a phase-specific value, falling back to the default for unknown phase identifiers.
template<class X>
constexpr X phaseSelector(char phase, X valA, X valB, X valC, X def) noexcept
{
    return ((phase == 'a') || (phase == '1')) ? valA :
        ((phase == 'b') || (phase == '2'))    ? valB :
        ((phase == 'c') || (phase == '3'))    ? valC :
                                                def;
}

/// Mathematical constant pi.
constexpr auto k_PI = 3.14159265358979323846;
/// Square root of three divided by two.
constexpr auto k_SQRT3_OVER_2 = 0.86602540378443864676;
/** multiplier constants for representation change*/
static constexpr std::complex<double> alpha0 = std::complex<double>(1.0, 0);
static constexpr std::complex<double> alpha(-0.5, -k_SQRT3_OVER_2);
static constexpr std::complex<double> alpha2(-0.5, k_SQRT3_OVER_2);

// constants for rotating a complex number by +120 and -120 degrees
static constexpr std::complex<double> rotp120(-0.5, k_SQRT3_OVER_2);
static constexpr std::complex<double> rotn120(-0.5, -k_SQRT3_OVER_2);

// TODO(phlpt): Add enable-if statements.
/// Generate a balanced three-phase vector of interleaved real and imaginary values from a polar
/// phasor.
template<class X>
X generate3PhaseVector(const X& val)
{
    X vvals;
    vvals.resize(6);

    auto A = std::polar(val[0], val[1]);
    auto B = A * rotn120;
    auto C = A * rotp120;
    vvals[0] = A.real();
    vvals[1] = A.imag();
    vvals[2] = B.real();
    vvals[3] = B.imag();
    vvals[4] = C.real();
    vvals[5] = C.imag();
    return vvals;
}

// TODO(phlpt): Add enable-if statements.
/// Generate a balanced three-phase vector of interleaved magnitudes and angles.
template<class X>
X generate3PhasePolarVector(const X& val)
{
    X vvals;
    vvals.resize(6);

    auto A = std::polar(val[0], val[1]);
    auto B = A * rotn120;
    auto C = A * rotp120;
    vvals[0] = std::abs(A);
    vvals[1] = std::arg(A);
    vvals[2] = std::abs(B);
    vvals[3] = std::arg(B);
    vvals[4] = std::abs(C);
    vvals[5] = std::arg(C);
    return vvals;
}

/// Return the real components of the transformed three-phase quantities.
template<class X>
X abcToPnzR(const X& abcR, const X& abcI)
{
    std::complex<double> A(abcR[0], abcI[0]);
    std::complex<double> B(abcR[1], abcI[1]);
    std::complex<double> C(abcR[2], abcI[2]);

    double P = abcR[0] + abcR[1] + abcR[2];

    std::complex<double> N = A + B * alpha + C * alpha2;
    std::complex<double> Z = A + B * alpha2 + C * alpha;

    return {P, N.real(), Z.real()};
}

/// Return the imaginary components of the transformed three-phase quantities.
template<class X>
X abcToPnzI(const X& abcR, const X& abcI)
{
    std::complex<double> A(abcR[0], abcI[0]);
    std::complex<double> B(abcR[1], abcI[1]);
    std::complex<double> C(abcR[2], abcI[2]);

    double Q = abcI[0] + abcI[1] + abcI[2];

    std::complex<double> N = A + B * alpha + C * alpha2;
    std::complex<double> Z = A + B * alpha2 + C * alpha;

    return {Q, N.imag(), Z.imag()};
}

/// Compute interleaved real and reactive power by phase from polar voltages and currents (angles in
/// degrees).
template<class X>
X threePhasePowerPolar(const X& V, const X& I)
{
    auto V1 = std::polar(V[0], V[1] * k_PI / 180.0);
    auto V2 = std::polar(V[2], V[3] * k_PI / 180.0);
    auto V3 = std::polar(V[4], V[5] * k_PI / 180.0);
    auto I1 = std::polar(I[0], I[1] * k_PI / 180.0);
    auto I2 = std::polar(I[2], I[3] * k_PI / 180.0);
    auto I3 = std::polar(I[4], I[5] * k_PI / 180.0);

    auto P1 = V1 * std::conj(I1);
    auto P2 = V2 * std::conj(I2);
    auto P3 = V3 * std::conj(I3);

    return {P1.real(), P1.imag(), P2.real(), P2.imag(), P3.real(), P3.imag()};
}
