/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */
#pragma once

#include "ControllerSignals.h"
#include "GridSubModel.h"
#include <array>
#include <string>
#include <vector>

namespace griddyn {

inline constexpr index_t limiterFieldCurrentInLocation =
    0;  //!< Input slot for generator field-current feedback.
inline constexpr index_t limiterIdInLocation = 1;  //!< Input slot for direct-axis stator current.
inline constexpr index_t limiterIqInLocation =
    2;  //!< Input slot for quadrature-axis stator current.
inline constexpr index_t limiterVdInLocation = 3;  //!< Input slot for direct-axis terminal voltage.
inline constexpr index_t limiterVqInLocation =
    4;  //!< Input slot for quadrature-axis terminal voltage.
inline constexpr count_t limiterMachineInputCount =
    5;  //!< Number of inputs supplied by the machine to a limiter.
inline constexpr index_t limiterFieldVoltageInLocation =
    5;  //!< Input slot for exciter field voltage.
inline constexpr index_t limiterStabilizingFeedbackInLocation =
    6;  //!< Input slot for exciter stabilizing feedback.
inline constexpr index_t limiterExciterFieldCurrentInLocation =
    7;  //!< Input slot for exciter field-current feedback.
inline constexpr index_t limiterExciterFeedbackInLocation =
    8;  //!< Input slot for additional exciter feedback such as the underexcitation signal.
inline constexpr count_t excitationLimiterInputCount =
    9;  //!< Total number of slots in the limiter input frame.

/** @brief Base implementation of a generic instantaneous excitation limiter.
 *
 * The generic model represents an instantaneous limiter action. Specific overexcitation and
 * underexcitation characteristics are implemented by derived models.
 * @ingroup gd_dynamics
 */
class ExcitationLimiter: public GridSubModel {
  public:
    const ModelDescription& getModelDescription() const override;
    /// Limiter roles for underexcitation or overexcitation control.
    enum class Role { UNDER, OVER };

    /// Construct an excitation limiter with the supplied object name.
    explicit ExcitationLimiter(const std::string& objName = "limiter_#");
    CoreObject* clone(CoreObject* obj = nullptr) const override;
    /// Return the limiter's assigned excitation role.
    Role role() const { return limiterRole; }
    /// Check whether the limiter model supports a requested role.
    virtual bool supportsRole(Role /*role*/) const { return true; }
    /** Extra exciter quantities required by this model's configured parameters. */
    virtual bool requiresExciterInput(index_t /*input*/) const { return false; }
    /// Assign the limiter to the requested role.
    void setRole(Role role);
    void set(std::string_view param, std::string_view val) override;
    void set(std::string_view param, double val, units::unit unitType = units::defunit) override;
    void dynObjectInitializeA(CoreTime time0, std::uint32_t flags) override;
    void dynObjectInitializeB(const IOdata& inputs,
                              const IOdata& desiredOutput,
                              IOdata& fieldSet) override;
    void residual(const IOdata& inputs,
                  const StateData& stateData,
                  double resid[],
                  const SolverMode& sMode) override;
    void algebraicUpdate(const IOdata& inputs,
                         const StateData& stateData,
                         double update[],
                         const SolverMode& sMode,
                         double alpha) override;
    void jacobianElements(const IOdata& inputs,
                          const StateData& stateData,
                          MatrixData<double>& matrixData,
                          const IOlocs& inputLocs,
                          const SolverMode& sMode) override;
    void timestep(CoreTime time, const IOdata& inputs, const SolverMode& sMode) override;
    const std::vector<stringVec>& inputNames() const override;
    const std::vector<stringVec>& outputNames() const override;

  private:
    struct Evaluation {
        double action = 0.0;
        std::array<double, excitationLimiterInputCount> derivatives{};
    };
    Evaluation evaluate(const IOdata& inputs) const;
    Role limiterRole = Role::OVER;
    double threshold = 0.0;
    double gain = 1.0;
    double maximumAction = 10.0;
    bool thresholdSet = false;
    bool roleInitialized = false;
};
}  // namespace griddyn
