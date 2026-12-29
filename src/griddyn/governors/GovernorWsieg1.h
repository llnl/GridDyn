/* Copyright (c) 2014-2026, Lawrence Livermore National Security
 * SPDX-License-Identifier: BSD-3-Clause */
#pragma once
#include "GovernorBlockDynamics.h"
#include <array>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace griddyn::governors {
/** WSIEG1 steam governor with a five-point valve-power curve and HP/LP outputs. */
class GovernorWsieg1 final: public detail::GovernorBlockDynamics<6, 2> {
  public:
    static constexpr index_t hpOutput = 0,  //!< Index of the high-pressure turbine power output.
        lpOutput = 1;  //!< Index of the low-pressure turbine power output.
    /// Construct a WSIEG1 governor with the supplied object name.
    explicit GovernorWsieg1(const std::string& name = "govWsieg1_#");
    const ModelDescription& getModelDescription() const override;
    CoreObject* clone(CoreObject* object = nullptr) const override;
    using Governor::set;
    void set(std::string_view parameter,
             double value,
             units::unit unitType = units::defunit) override;
    double get(std::string_view parameter, units::unit unitType = units::defunit) const override;
    /// Validate the WSIEG1 parameter configuration.
    void validateParameters();
    void dynObjectInitializeA(CoreTime time, std::uint32_t flags) override;
    void dynObjectInitializeB(const IOdata& inputs, const IOdata& desired, IOdata& fields) override;
    bool setOutputInitializationTarget(index_t output, double target) override;
    const std::vector<stringVec>& outputNames() const override;
    /// Evaluate the governor's block roots and the valve backlash switching boundary.
    /// @param inputs Governor signals at the evaluation point.
    /// @param data Current solver state.
    /// @param[out] roots Solver root array.
    /// @param mode Solver mode used to locate states and roots.
    void rootTest(const IOdata& inputs,
                  const StateData& data,
                  double roots[],
                  const SolverMode& mode) override;
    /// Update the valve backlash and block limit state at the current operating point.
    /// @param inputs Governor signals at the evaluation point.
    /// @param data Current solver state.
    /// @param mode Solver mode used for the current evaluation.
    /// @param level Requested depth of the root check.
    /// @return Change code for any update to the model or solver configuration.
    ChangeCode rootCheck(const IOdata& inputs,
                         const StateData& data,
                         const SolverMode& mode,
                         CheckLevel level) override;

  private:
    Evaluation evaluateBlocks(const IOdata& inputs, const double states[]) const override;
    Signal backlash(const Signal& valve) const;
    double valveVelocity(const Evaluation& result, double valve) const;
    double explicitStepLimit() const override;
    double opening = 0.4, closing = -0.4, db1 = 0.0006, errorStep = 0.0, db2 = 0.0, blocking = 0.0;
    std::array<double, 4> time{{0.25, 10.0, 0.588, 0.0}};
    std::array<double, 8> fraction{{0.307, 0.0, 0.0, 0.23, 0.2315, 0.2315, 0.0, 0.0}};
    std::array<double, 5> gate{{0.0, 0.25, 0.5, 0.75, 2.0}};
    std::array<double, 5> power{{0.0, 0.25, 0.5, 0.75, 2.0}};
    detail::GovernorCurve valveCurve;
    double referenceOffset = 0.0;
    double heldValve = 0.0;
    int backlashDirection = 0;
    std::array<double, 2> initialTargets{};
    std::array<bool, 2> targetSet{};
    IOdata initialInputs;
    bool initialized = false;
};
}  // namespace griddyn::governors
