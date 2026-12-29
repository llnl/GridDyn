/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

/** @file
@brief file containing classes and types for managing information about FMU's
*/

#include "../FMI2/fmi2TypesPlatform.h"
#include "fmiEnumDefinitions.h"
#include "fmiUnits.h"
#include "utilities/MatrixDataOrdered.hpp"

#ifdef __GNUC__
#    pragma GCC diagnostic push
#    pragma GCC diagnostic ignored "-Wshadow"
#    include <boost/container/small_vector.hpp>
#    pragma GCC diagnostic pop
#else
#    include <boost/container/small_vector.hpp>
#endif

#include <bitset>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

/** data class containing the default experiment information*/
class FmuDefaultExperiment {
  public:
    double startTime = 0.0;  //!< Suggested experiment start time in seconds.
    double stopTime = 0.0;  //!< Suggested experiment stop time in seconds.
    double stepSize = 0.00;  //!< Suggested communication or integration step size in seconds.
    double tolerance = 1e-8;  //!< Suggested relative tolerance for the experiment.
};

/** data class containing information about a variable*/
class VariableInformation {
  public:
    int index = -1;  //!< Zero-based position in the parsed variable list, or -1 if unset.
    /// Referenced state index from the derivative attribute, or -1 if absent.
    int derivativeIndex = -1;
    /// FMI value reference used by the binary to read or write the variable.
    fmi2ValueReference valueRef = 0;
    int aliasIndex = 0;  //!< Index reserved for the variable's alias association.
    std::string name;  //!< Name from the scalar variable declaration.
    std::string description;  //!< Optional human-readable description from the model description.
    std::string declType;  //!< Name of the declared type, if one is specified.
    std::string unit;  //!< Unit attached to the variable's value.
    std::string displayUnit;  //!< Unit suggested for displaying the variable's value.
    /// Whether the variable is a difference between quantities. Unset uses the declared type.
    std::optional<bool> relativeQuantity;
    std::string initial;  //!< Initial value category or type-specific start value.
    bool multiSet = false;  //!< Whether the input allows multiple sets at the same time instant.
    bool reinit = false;  //!< Whether the state can be reinitialized at an event.
    bool derivative = false;  //!< Whether the variable represents a continuous-state derivative.
    bool isAlias = false;  //!< Whether the variable is an alias for another variable.
    /// When the variable's value is allowed to change.
    FmiVariability variability = FmiVariabilityType::CONTINUOUS;
    /// Role of the variable at the FMU interface.
    FmiCausality causality = FmiCausalityType::LOCAL;
    FmiVariableTypeInfo type = FmiVariableType::REAL;  //!< Scalar type used to access the variable.
    double start = 0;  //!< Numeric start value from the variable declaration.
    double min = -1e48;  //!< Lower bound from the variable declaration.
    double max = 1e48;  //!< Upper bound from the variable declaration.
};

/**data class matching the definition of an FMI type*/
class FmiTypeDefinition {
  public:
    std::string name;  //!< Type name referenced by scalar variable declarations.
    std::string description;  //!< Human-readable description of the declared type.
    std::string quantity;  //!< Physical quantity associated with the type.
    std::string unit;  //!< Unit in which values of this type are stored.
    std::string displayUnit;  //!< Unit suggested for displaying values of this type.
    FmiVariableTypeInfo type;  //!< Underlying FMI scalar type.
    /// Whether values of this type represent differences between quantities.
    bool relativeQuantity = false;
    bool unbounded = false;  //!< Whether the type can take unbounded values.
    double min{-1e48};  //!< Lower bound declared for the type.
    double max{1e48};  //!< Upper bound declared for the type.
    double nominal{1.0};  //!< Nominal value used to scale values of the type.
};

/** class for storing references to fmi variables*/
class FmiVariableSet {
  public:
    FmiVariableSet();
    /// Construct a set containing one value reference.
    FmiVariableSet(fmi2ValueReference newvr);
    /// Copy the value references and the associated scalar type.
    FmiVariableSet(const FmiVariableSet& vset);
    /// Move the value references and carry over the associated scalar type.
    FmiVariableSet(FmiVariableSet&& vset);

    /// Replace the set with a copy of another set.
    FmiVariableSet& operator=(const FmiVariableSet& other);
    /// Replace the set by moving another set's contents.
    FmiVariableSet& operator=(FmiVariableSet&& other);

    /// Return a pointer to the contiguous reference array, valid until the set changes.
    const fmi2ValueReference* getValueReferences() const;
    /// Return the number of references in the array.
    size_t getVrCount() const;
    /// Return the scalar type associated with the references.
    FmiVariableType getType() const;
    /** add a new reference
    @param[in] newvr the value reference to add
    */
    void push(fmi2ValueReference newvr);
    /** add a variable set the existing variable set*
    @param[in] vset the variableSet to add
    */
    void push(const FmiVariableSet& vset);
    /** reserve a set amount of space in the set
    @param[in] newSize the number of elements to reserve*/
    void reserve(size_t newSize);
    /// Remove the requested value reference if it is present.
    void remove(fmi2ValueReference rmvr);
    /// Remove all value references from the set.
    void clear();

  private:
    FmiVariableTypeInfo type = FmiVariableType::REAL;
    // boost::container::small_vector<fmi2ValueReference, 4> vrset;
    std::vector<fmi2ValueReference> vrset;
};

class ReaderElement;
/** class to extract and store the information in an FMU XML file*/
class FmiInfo {
  private:
    std::map<std::string, std::string> headerInfo;  //!< the header information contained in strings
    double fmiVersion = 0.0;  //!< the fmi version used
    int maxOrder = 0;  //!< the maximum derivative order for CoSimulation FMU's
    std::bitset<32> capabilities;  //!< union of the interface capabilities
    std::bitset<32> meCapabilities;  //!< capabilities declared for the Model Exchange interface
    std::bitset<32> csCapabilities;  //!< capabilities declared for the Co-Simulation interface
    int eventIndicators{
        0};  //!< number of event indicators reported by the Model Exchange interface
    std::vector<VariableInformation> variables;  //!< information all the defined variables
    std::vector<FmiUnit> units;  //!< all the units defined in the FMU
    std::vector<FmiTypeDefinition> types;  //!< the types defined by the FMU
    FmuDefaultExperiment
        defaultExperiment;  //!< the information about the specified default experiment

    std::map<std::string, int>
        variableLookup;  //!< map translating strings to indices into the variables array

    MatrixDataOrdered<SparseOrdering::ROW_ORDERED, int>
        outputDep;  //!< the output dependency information
    MatrixDataOrdered<SparseOrdering::ROW_ORDERED, int>
        derivDep;  //!< the derivative dependency information
    MatrixDataOrdered<SparseOrdering::ROW_ORDERED, int>
        unknownDep;  //!< the initial unknown dependency information
    std::vector<int> outputs;  //!< a list of the output indices
    std::vector<int> parameters;  //!< a list of all the parameters
    std::vector<int> local;  //!< a list of the local variables
    std::vector<int> states;  //!< a list of the states
    std::vector<int> deriv;  //!< a list of the derivative information
    std::vector<int> initUnknown;  //!< a list of the unknowns
    std::vector<int> inputs;  //!< a list of the inputs
  public:
    FmiInfo();
    /// Construct metadata by reading the given FMI model description XML file.
    explicit FmiInfo(const std::string& xmlFile);
    /// Read the model header, units, variables, and dependency structure from an XML file.
    /// On an unsupported version the header values are retained for diagnostics, but the
    /// structure is not loaded.
    /// @param xmlFile Path to the model description.
    /// @return 0 on success, or one of invalidDescription, invalidVersion, or unsupportedVersion.
    int loadFile(const std::string& xmlFile);
    /// Return code when the file cannot be read or is not an fmiModelDescription.
    static constexpr int invalidDescription{-1};
    /// Return code when the fmiVersion attribute is missing.
    static constexpr int invalidVersion{-2};
    /// Return code when the fmiVersion is not supported by this loader (only FMI 2.0 is).
    static constexpr int unsupportedVersion{-3};
    /** check if a given flag is set in either interface*/
    bool checkFlag(FmuCapabilityFlags flag) const;
    /** check if a given flag is set for the selected interface*/
    bool checkFlag(FmuCapabilityFlags flag, FmuType interfaceType) const;
    /// Return the maximum output derivative order declared by the Co-Simulation interface.
    int getMaxOutputDerivativeOrder() const { return maxOrder; }
    /** get the counts for various items in a fmu
    @param[in] countType the type of counts to get
    @return the count*/
    int getCounts(const std::string& countType) const;
    /// Return a string-valued header field, or an empty string for an absent field.
    const std::string& getString(const std::string& field) const;
    /** get a Real variable by name*/
    double getReal(const std::string& field) const;
    /// Look up variable metadata by name. An unknown name returns an entry with index -1.
    const VariableInformation& getVariableInformation(const std::string& variableName) const;
    /// Look up variable metadata by zero-based index. An invalid index returns an entry with index
    /// -1.
    const VariableInformation& getVariableInformation(unsigned int index) const;
    /// Return the unit mapping for a real variable, resolving the declared type's unit if the
    /// variable has none. Non-real variables map to an empty unit.
    [[nodiscard]] FmiUnitMapping unitMapping(const VariableInformation& variable) const;
    /** get a set of variables for the specified parameters*/
    FmiVariableSet getReferenceSet(const std::vector<std::string>& variableList) const;
    /** get a variable set with a single member*/
    FmiVariableSet getVariableSet(const std::string& variable) const;
    /** get a variable set with a single member based on index*/
    FmiVariableSet getVariableSet(unsigned int index) const;
    /** get a set of the current outputs*/
    FmiVariableSet getOutputReferences() const;
    /** get a set of the current inputs*/
    FmiVariableSet getInputReferences() const;
    /** get a list of variable names by type
    @param[in] type the type of variable
    @return a vector of strings with the names of the variables
    */
    std::vector<std::string> getVariableNames(const std::string& type) const;
    /** get a list of variable indices by type
    @param[in] type the type of variable
    @return a vector of ints with the indices of the variables
    */
    const std::vector<int>& getVariableIndices(const std::string& type) const;
    /** get the variable indices of the derivative dependencies*/
    const std::vector<std::pair<index_t, int>>& getDerivDependencies(int variableIndex) const;
    /// Return the variable indices and dependency kinds for the specified output.
    const std::vector<std::pair<index_t, int>>& getOutputDependencies(int variableIndex) const;
    /// Return the variable indices and dependency kinds for the specified initial unknown.
    const std::vector<std::pair<index_t, int>>& getUnknownDependencies(int variableIndex) const;

  private:
    void loadFmiHeader(std::shared_ptr<ReaderElement>& readerElementPtr);
    void loadVariables(std::shared_ptr<ReaderElement>& readerElementPtr);
    void loadUnitInformation(std::shared_ptr<ReaderElement>& readerElementPtr);
    void loadTypeInformation(std::shared_ptr<ReaderElement>& readerElementPtr);
    void loadStructure(std::shared_ptr<ReaderElement>& readerElementPtr);
};

/// Operating mode tracked for a Model Exchange or Co-Simulation instance.
enum class FmuMode {
    INSTANTIATED_MODE,  //!< The component has been instantiated and can be configured.
    INITIALIZATION_MODE,  //!< The instance is accepting initialization values.
    CONTINUOUS_TIME_MODE,  //!< The Model Exchange instance is evaluating continuous-time equations.
    EVENT_MODE,  //!< The Model Exchange instance is updating discrete states.
    STEP_MODE,  //!< step Mode is a synonym for event mode that make more sense for cosimulation
    TERMINATED,  //!< The experiment has ended.
    ERROR,  //!< The wrapper is tracking an error state.
};

/// Check the variable's type and causality. An input also matches parameter causality.
/// Use FmiVariableType::NUMERIC to accept real, integer, Boolean, and enumeration variables.
bool checkType(const VariableInformation& info, FmiVariableType type, FmiCausalityType caus);
