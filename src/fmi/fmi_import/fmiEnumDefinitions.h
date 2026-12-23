/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include <string>

/** enumeration of the known fmu types*/
enum class FmuType {
    UNKNOWN,  //!< unknown fmu type
    MODEL_EXCHANGE,  //!< fmi for model exchange
    COSIMULATION,  //!< fmi for cosimulation
};

enum class FmiVariabilityType {
    CONTINUOUS = 0,
    CONSTANT,
    FIXED,
    TUNABLE,
    DISCRETE,
    UNKNOWN,
};
/** class wrapper for fmi variability
 */
class FmiVariability {
  public:
    FmiVariabilityType variability;  //!< variability data member

    /// Parse the variability attribute from the model description.
    FmiVariability(const std::string& vstring);
    /// Wrap an already decoded variability value.
    FmiVariability(FmiVariabilityType type): variability(type) {}
    /// Return the variability name as a string.
    std::string to_string() const;
    /// Compare the stored variability with an enumeration value.
    bool operator==(FmiVariabilityType type) const { return (variability == type); }
    /// Compare two descriptors by their stored variability.
    bool operator==(const FmiVariability v) const { return (v.variability == variability); }
    /// Return the stored variability enumeration.
    FmiVariabilityType value() const { return variability; }
};

enum class FmiCausalityType {
    LOCAL,
    PARAMETER,
    CALCULATED_PARAMETER,
    INPUT,
    OUTPUT,
    INDEPENDENT,
    UNKNOWN,
    ANY,
};

/// Wrapper for the causality attribute of an FMI scalar variable.
class FmiCausality {
  public:
    FmiCausalityType causality;  //!< causality data member

    /// Parse the causality attribute from the model description.
    FmiCausality(const std::string& vstring);
    /// Wrap an already decoded causality value.
    FmiCausality(FmiCausalityType type): causality(type) {}
    /// Return the causality name as a string.
    std::string to_string() const;
    /// Compare the stored causality with an enumeration value.
    bool operator==(FmiCausalityType type) const { return (causality == type); }
    /// Compare two descriptors by their stored causality.
    bool operator==(const FmiCausality v) const { return (v.causality == causality); }
    /// Return the stored causality enumeration.
    FmiCausalityType value() const { return causality; }
};

enum class FmiVariableType {
    REAL = 0,
    INTEGER,
    BOOLEAN,
    STRING,
    ENUMERATION,
    UNKNOWN,
    NUMERIC,  //!< not used directly in an fmu but intended to catch all numeric in search
              //!< operations
};

/// Wrapper for the scalar type of an FMI variable.
class FmiVariableTypeInfo {
  public:
    FmiVariableType variable = FmiVariableType::REAL;  //!< variable type data member
    FmiVariableTypeInfo() {}
    /// Parse the scalar type name from the model description.
    FmiVariableTypeInfo(const std::string& vstring);
    /// Wrap an already decoded scalar type.
    FmiVariableTypeInfo(FmiVariableType type): variable(type) {}
    /// Return the scalar type name as a string.
    std::string to_string() const;
    /// Compare the stored scalar type with an enumeration value.
    bool operator==(FmiVariableType type) const { return (variable == type); }
    /// Check whether the stored scalar type differs from the given value.
    bool operator!=(FmiVariableType type) const { return (variable != type); }
    /// Compare two descriptors by their stored scalar type.
    bool operator==(const FmiVariableTypeInfo v) const { return (v.variable == variable); }
    /// Return the stored scalar type enumeration.
    FmiVariableType value() const { return variable; }
};

enum class FmiDependencyType {
    DEPENDENT = 0,
    CONSTANT,
    FIXED,
    TUNABLE,
    DISCRETE,
    INDEPENDENT,
    UNKNOWN,
};

/// Wrapper for the kind assigned to a model-structure dependency.
class FmiDependencyTypeInfo {
  public:
    FmiDependencyType dependency = FmiDependencyType::DEPENDENT;  //!< dependency data member
    FmiDependencyTypeInfo() {}
    /// Parse the dependency kind from the model description.
    FmiDependencyTypeInfo(const std::string& vstring);
    /// Wrap an already decoded dependency kind.
    FmiDependencyTypeInfo(FmiDependencyType type): dependency(type) {}
    /// Return the dependency kind as a string.
    std::string to_string() const;
    /// Compare the stored dependency kind with an enumeration value.
    bool operator==(FmiDependencyType type) const { return (dependency == type); }
    /// Compare two descriptors by their stored dependency kind.
    bool operator==(const FmiDependencyTypeInfo v) const { return (v.dependency == dependency); }
    /// Return the stored dependency-kind enumeration.
    FmiDependencyType value() const { return dependency; }
};

enum FmuCapabilityFlags : int {
    MODEL_EXCHANGE_CAPABLE,
    CO_SIMULATION_CAPABLE,
    CAN_GET_AND_SET_FMU_STATE,
    PROVIDES_DIRECTIONAL_DERIVATIVE,
    CAN_SERIALIZE_FMU_STATE,
    NEEDS_EXECUTION_TOOL,
    COMPLETED_INTEGRATOR_STEP_NOT_NEEDED,
    CAN_HANDLE_VARIABLE_COMMUNICATION_STEP_SIZE,
    CAN_INTERPOLATE_INPUTS,
    CAN_RUN_ASYNCHRONOUSLY,
    CAN_BE_INSTANTIATED_ONLY_ONCE_PER_PROCESS,
    CAN_NOT_USE_MEMORY_MANAGEMENT_FUNCTIONS,

};
