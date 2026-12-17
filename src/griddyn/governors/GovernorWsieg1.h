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
    static constexpr index_t hpOutput = 0, lpOutput = 1;
    explicit GovernorWsieg1(const std::string& name = "govWsieg1_#");
    const ModelDescription& getModelDescription() const override;
    CoreObject* clone(CoreObject* object = nullptr) const override;
    using Governor::set;
    void set(std::string_view parameter,
             double value,
             units::unit unitType = units::defunit) override;
    void validateParameters();
    void dynObjectInitializeA(CoreTime time, std::uint32_t flags) override;
    void dynObjectInitializeB(const IOdata& inputs, const IOdata& desired, IOdata& fields) override;
    bool setOutputInitializationTarget(index_t output, double target) override;
    const std::vector<stringVec>& outputNames() const override;
    void rootTest(const IOdata& inputs,
                  const StateData& data,
                  double roots[],
                  const SolverMode& mode) override;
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
