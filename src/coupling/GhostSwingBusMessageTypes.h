/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include <climits>
#include <vector>

namespace griddyn {
/// MPI message tags used for ghost swing bus coupling.
enum class MessageTags {
    MODEL_SPEC = 1,
    VOLTAGE_STEP = 2,
    CURRENT = 3,
    STOP = 4,
};
/**
 * Voltage message sent from transmission to distribution.
 */

struct ThreePhaseValue {
    /// Real components indexed by phase.
    double real[3];
    /// Imaginary components indexed by phase.
    double imag[3];
};

/// Voltage message sent from transmission to distribution.
struct VoltageMessage {
    /// Three-phase voltage values carried by the message.
    ThreePhaseValue voltage[3];  // LEB: Start with 3 for now...grow later
    /// Number of valid three-phase voltage values.
    int numThreePhaseVoltage;
    /// Time increment associated with the voltage step.
    unsigned int deltaTime;
};

/**
 * Current message sent from distribution to transmission.
 */
struct CurrentMessage {
    /// Three-phase current values carried by the message.
    ThreePhaseValue current[3];
    /// Number of valid three-phase current values.
    int numThreePhaseCurrent;
};

/**
 * Command line message to initialize a new distribution system model.
 */

#ifndef PATH_MAX
#    define PATH_MAX 128
#endif

/// Command-line data used to initialize a distribution model.
typedef struct {
    /// Null-terminated command-line argument buffer.
    char arguments[PATH_MAX * 4];
} CommandLineMessage;

}  // namespace griddyn
