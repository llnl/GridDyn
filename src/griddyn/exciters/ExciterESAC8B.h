/* Copyright (c) 2014-2026, Lawrence Livermore National Security
 * SPDX-License-Identifier: BSD-3-Clause */
#pragma once
#include "ExciterBlockDynamics.h"
#include <string>
#include <utility>

namespace griddyn::exciters {
/** Legacy 15-parameter PSS/E ESAC8B, following OPAL-RT's ESAC8B.mo.
 * The unbounded PID integral drives a bounded regulator lag and a
 * nonnegative field integrator. It has no AC8B rectifier or PID-output limit.
 */
class ExciterESAC8B final: public detail::ExciterBlockDynamics<5> {
  public:
    /// Construct an excitation model with the supplied object name.
    explicit ExciterESAC8B(const std::string& name = "exciterESAC8B_#");
    const ModelDescription& getModelDescription() const override;
    CoreObject* clone(CoreObject* object = nullptr) const override;
    using Exciter::set;
    void set(std::string_view parameter,
             double value,
             units::unit unitType = units::defunit) override;
    void dynObjectInitializeA(CoreTime time, std::uint32_t flags) override;
    /// Validate the ESAC8B parameter configuration.
    void validateParameters();
    void dynObjectInitializeB(const IOdata& inputs, const IOdata& desired, IOdata& fields) override;
    bool supportsLimiterSignal(ExciterLimiterSignal signal) const override;
    bool providesLimiterFeedback(ExciterFeedbackSignal signal) const override;
    ExciterFeedbackData getLimiterFeedback(ExciterFeedbackSignal signal,
                                           const IOdata& inputs,
                                           const StateData& data,
                                           const SolverMode& mode) const override;

  private:
    Evaluation evaluateBlocks(const IOdata& inputs, const double states[]) const override;
    double explicitStepLimit() const override;
    std::pair<double, double> saturation(double field) const;
    double Tr = 0.02, Kp = 100.0, Ki = 0.8, Kd = 0.8, Td = 1.0;
    double Te = 0.08, Ke = 0.5, E1 = 4.0, Se1 = 0.4, E2 = 5.0, Se2 = 0.5;
    double saturationA = 0.0, saturationB = 0.0;
    double effectiveKe = 0.5, effectiveVrmax = 9.0, effectiveVrmin = -5.0;
};
}  // namespace griddyn::exciters
