/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../ControlSignalRouting.h"
#include "../Generator.h"
#include "../renewables/RenewableComponent.h"
#include <array>
#include <string>
#include <utility>
#include <vector>

namespace griddyn {
class REPCB;
class BusMeasurementSensor;
class DynamicGenerator;
class GridBus;

/** Generator host for independently replaceable renewable dynamic components. */
class RenewableGenerator: public Generator {
  public:
    /** Check whether this generator can join a shared plant before binding its devices. */
    void validateSharedPlantController() const;
    /// Bind this generator's active and reactive reference increments to a shared plant controller.
    void setSharedPlantController(std::string plantName, index_t deviceIndex);
    const ModelDescription& getModelDescription() const override;
    /// Construct a renewable generator host with the supplied name.
    explicit RenewableGenerator(const std::string& name = "renGen_$");
    CoreObject* clone(CoreObject* obj = nullptr) const override;

    using Generator::add;
    using Generator::getReactivePower;
    using Generator::getRealPower;
    void add(GridSubModel* obj) override;
    void remove(CoreObject* obj) override;
    CoreObject* find(std::string_view object) const override;
    CoreObject* getSubObject(std::string_view typeName, index_t num) const override;
    /// Check whether the configured renewable model can follow an active-power schedule.
    bool supportsActivePowerSchedule() const;
    /** Allow structural edits before a new full dynamic initialization. */
    void resetSignalRoutesForDynamicInitialization();

    void dynObjectInitializeA(CoreTime time0, std::uint32_t flags) override;
    void dynObjectInitializeB(const IOdata& inputs,
                              const IOdata& desiredOutput,
                              IOdata& fieldSet) override;
    void setState(CoreTime time,
                  const double state[],
                  const double dstateDt[],
                  const SolverMode& sMode) override;
    void guessState(CoreTime time,
                    double state[],
                    double dstateDt[],
                    const SolverMode& sMode) override;
    void residual(const IOdata& inputs,
                  const StateData& stateDataValue,
                  double resid[],
                  const SolverMode& sMode) override;
    void derivative(const IOdata& inputs,
                    const StateData& stateDataValue,
                    double deriv[],
                    const SolverMode& sMode) override;
    void algebraicUpdate(const IOdata& inputs,
                         const StateData& stateDataValue,
                         double update[],
                         const SolverMode& sMode,
                         double alpha) override;
    void timestep(CoreTime time, const IOdata& inputs, const SolverMode& sMode) override;
    void jacobianElements(const IOdata& inputs,
                          const StateData& stateDataValue,
                          MatrixData<double>& matrixDataValue,
                          const IOlocs& inputLocs,
                          const SolverMode& sMode) override;
    IOdata getOutputs(const IOdata& inputs,
                      const StateData& stateDataValue,
                      const SolverMode& sMode) const override;
    double getRealPower(const IOdata& inputs,
                        const StateData& stateDataValue,
                        const SolverMode& sMode) const override;
    double getReactivePower(const IOdata& inputs,
                            const StateData& stateDataValue,
                            const SolverMode& sMode) const override;
    void outputPartialDerivatives(const IOdata& inputs,
                                  const StateData& stateDataValue,
                                  MatrixData<double>& matrixDataValue,
                                  const SolverMode& sMode) override;
    void ioPartialDerivatives(const IOdata& inputs,
                              const StateData& stateDataValue,
                              MatrixData<double>& matrixDataValue,
                              const IOlocs& inputLocs,
                              const SolverMode& sMode) override;
    void rootTest(const IOdata& inputs,
                  const StateData& stateDataValue,
                  double roots[],
                  const SolverMode& sMode) override;
    void rootTrigger(CoreTime time,
                     const IOdata& inputs,
                     const std::vector<int>& rootMask,
                     const SolverMode& sMode) override;
    ChangeCode rootCheck(const IOdata& inputs,
                         const StateData& stateDataValue,
                         const SolverMode& sMode,
                         CheckLevel level) override;
    count_t outputDependencyCount(index_t num, const SolverMode& sMode) const override;

  private:
    static constexpr std::size_t roleCount = static_cast<std::size_t>(RenewableRole::count);
    std::array<RenewableComponent*, roleCount> components{};
    std::string sharedPlantName;
    index_t sharedPlantDevice = kNullLocation;
    TerminalElectricalModel* electricalModel = nullptr;
    std::array<ControlSignalRouting, roleCount> signalBindings;
    std::vector<BusMeasurementSensor*> boundSensors;
    bool signalBindingsReady = false;

    IOdata modelInputs(const RenewableComponent* model,
                       const IOdata& inputs,
                       const StateData& stateDataValue,
                       const SolverMode& sMode) const;
    ControlSignalInputLocations modelInputMap(const RenewableComponent* model,
                                              const IOdata& inputs,
                                              const StateData& stateDataValue,
                                              const IOlocs& inputLocs,
                                              const SolverMode& sMode) const;
    void validateAssembly() const;
    void compileSignalBindings();
    ControlSignalRoute resolveSignalRoute(const RenewableComponent* model,
                                          const RenewablePort& port);
    std::pair<const REPCB*, index_t> sharedPlantSource(const RenewableComponent* model,
                                                       const RenewablePort& port) const;
    std::pair<BusMeasurementSensor*, index_t> measurementSource(const RenewableComponent* model,
                                                                RenewableSignal signal) const;
    DynamicGenerator* machineSource(const RenewableComponent* model, RenewableSignal signal) const;
    GridBus* signalBusSource(const RenewableComponent* model, RenewableSignal signal) const;
    GridBus* regulationSource(const RenewableComponent* model) const;
    static std::size_t roleIndex(RenewableRole role);
};

}  // namespace griddyn
