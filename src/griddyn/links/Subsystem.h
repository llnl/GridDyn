/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../GridArea.h"
#include "../Link.h"
#include <queue>
#include <string>
#include <vector>

namespace griddyn {
/** @brief class defining a subsystem which is a set of components which link other components
 built on the link model a subsystem contains an area so the whole simulation can be contained in
 layers
*/
class Subsystem: public Link {
  public:
    const ModelDescription& getModelDescription() const override;
    /// Operating flags for a composite link containing a subsystem.
    enum SubsystemFlags {
        DIRECT_CONNECTION = OBJECT_FLAG5,  //!< flag indicating directly connected objects (skipping
                                           //!< the terminal link structure)
    };

  protected:
    count_t m_terminals = 0;  //!< the number of terminals
    std::vector<Link*>
        terminalLink;  //!< list of internal links which make the external connections
    std::vector<index_t>
        cterm;  //!< the index of the terminal on the terminalLinks which make the connection
    std::vector<GridBus*>
        terminalBus;  //!< list of buses which attach to the external terminal points

    GridArea subarea;  //!<  a container area
    std::vector<double> Pout;  //!< vector of output powers on each of the terminals
    std::vector<double> Qout;  //!< vector of output reactive powers on each of the terminals
  public:
    /** @brief default constructor
  @param[in] terminals Number of terminals in the subsystem.
  @param[in] objName Name of the new object.
  */
    Subsystem(count_t terminals, const std::string& objName = "subsystem_$");

    /// Construct a subsystem with the supplied object name and default terminal count.
    Subsystem(const std::string& objName = "subsystem_$");
    ~Subsystem() override;
    /** @brief the destructor*/
    virtual CoreObject* clone(CoreObject* obj = nullptr) const override;
    // add components
    virtual void add(CoreObject* obj) override;
    // remove components
    virtual void remove(CoreObject* obj) override;

    // get component models
    virtual GridBus* getBus(index_t num) const override;
    virtual Link* getLink(index_t num) const override;
    virtual Relay* getRelay(index_t num) const override;
    virtual GridArea* getArea(index_t num) const override;
    /// Return an area of the internal subsystem by index.
    GridArea* getGridArea(index_t num) const;
    // dynInitializeB

    virtual void pFlowObjectInitializeA(CoreTime time0, std::uint32_t flags) override;

    virtual void pFlowCheck(std::vector<Violation>& violationVector) override;
    // dynInitializeB dynamics
    virtual void dynObjectInitializeA(CoreTime time0, std::uint32_t flags) override;

    virtual void timestep(CoreTime time, const IOdata& inputs, const SolverMode& sMode) override;

    /** @brief relic of something not used to my knowledge*/
    virtual void updateTheta(CoreTime /*time*/) {}

    // parameter set functions
    virtual void set(std::string_view param, std::string_view val) override;
    virtual void
        set(std::string_view param, double val, units::unit unitType = units::defunit) override;
    void setAll(std::string_view type,
                std::string_view param,
                double val,
                units::unit unitType = units::defunit) override;

    virtual double get(std::string_view param,
                       units::unit unitType = units::defunit) const override;

    // find components
    virtual CoreObject* find(std::string_view objName) const override;
    virtual CoreObject* getSubObject(std::string_view typeName, index_t num) const override;
    virtual CoreObject* findByUserID(std::string_view typeName, index_t searchID) const override;
    // solver functions

    virtual ChangeCode
        powerFlowAdjust(const IOdata& inputs, std::uint32_t flags, CheckLevel level) override;

    virtual void setState(CoreTime time,
                          const double state[],
                          const double dstateDt[],
                          const SolverMode& sMode) override;
    // for identifying which variables are algebraic vs differential
    /** @brief do a local converge on the components in the area
   a wrapper around the area->converge function
  @param[in] time the time
  @param[in] state the system state
  @param[in] dstateDt the time derivative of the state
  @param[in] sMode the SolverMode corresponding to the state
  @param[in] tol  the tolerance to do the convergence
  @param[in] mode the mode of convergence
  */
    virtual void converge(CoreTime time,
                          double state[],
                          double dstateDt[],
                          const SolverMode& sMode,
                          ConvergeMode mode = ConvergeMode::BLOCK_ITERATION,
                          double tol = 0.01) override;
    virtual void updateLocalCache() override;
    virtual void updateLocalCache(const IOdata& inputs,
                                  const StateData& stateData,
                                  const SolverMode& sMode) override;

    virtual void reset(ResetLevels level) override;
    // root finding functions

    // grab information

    /** @brief flag all the voltage states
  *@param[out] vStates a vector with a value of 1.0 for all voltage states and 0 otherwise
  @param[in] sMode the SolverMode to get the voltage state indicators for
  */
    void getVoltageStates(double vStates[], const SolverMode& sMode);

    bool switchTest() const override;
    bool switchTest(index_t num) const override;
    void switchMode(index_t num, bool mode) override;
    // is connected
    virtual bool isConnected() const override;

    virtual int fixRealPower(double power,
                             id_type_t measureTerminal,
                             id_type_t fixedterminal = 0,
                             units::unit unitType = units::defunit) override;
    virtual int fixPower(double rPower,
                         double qPower,
                         id_type_t measureTerminal,
                         id_type_t fixedterminal = 0,
                         units::unit unitType = units::defunit) override;

    virtual void followNetwork(int network, std::queue<GridBus*>& stk) override;
    virtual void updateBus(GridBus* bus, index_t busnumber) override;

    virtual double quickupdateP() override;

    double remainingCapacity() const override;
    double getAngle() const override;
    double getAngle(const double state[], const SolverMode& sMode) const override;
    virtual double getRealImpedance(id_type_t busId = invalid_id_value) const override;
    virtual double getImagImpedance(id_type_t busId = invalid_id_value) const override;
    virtual double getTotalImpedance(id_type_t busId = invalid_id_value) const override;
    virtual double getCurrent(id_type_t busId = invalid_id_value) const override;
    virtual double getRealCurrent(id_type_t busId = invalid_id_value) const override;
    virtual double getImagCurrent(id_type_t busId = invalid_id_value) const override;

    virtual double getRealPower(
        id_type_t busId = invalid_id_value) const override;  // function to return the real flow in
    virtual double getReactivePower(id_type_t busId = invalid_id_value)
        const override;  // function to return the reactive power in
    virtual count_t terminalCount() const override { return m_terminals; }
    double getLoss() const override;
    double getReactiveLoss() const override;
    virtual double getMaxTransfer() const override;

    // dynInitializeB power flow

    // for computing all the Jacobian elements at once
    using Link::ioPartialDerivatives;
    virtual void ioPartialDerivatives(id_type_t busId,
                                      const StateData& stateData,
                                      MatrixData<double>& jacobian,
                                      const IOlocs& inputLocs,
                                      const SolverMode& sMode) override;
    using Link::outputPartialDerivatives;
    virtual void outputPartialDerivatives(id_type_t busId,
                                          const StateData& stateData,
                                          MatrixData<double>& jacobian,
                                          const SolverMode& sMode) override;

    // virtual void busResidual(index_t busId, const StateData&sD, double *Fp, double *Fq, const
    // SolverMode &sMode);
    virtual IOdata getOutputs(const IOdata& inputs,
                              const StateData& stateData,
                              const SolverMode& sMode) const override;
    virtual IOdata getOutputs(id_type_t busId,
                              const StateData& stateData,
                              const SolverMode& sMode) const override;
    // TODO(phlpt): Add the other getOutput functions.
  protected:
    /** @brief get a vector with pointers to all the buses
   wrapper around the corresponding area function
  @param[out] busVector a vector of all the buses
  @param[in] start the index where to start placing the buses
  */
    count_t getBusVector(std::vector<GridBus*>& busVector, index_t start = 0);
    /** @brief change the number of terminals
  @param[in] newSize  the desired number of terminals
  */
    void resize(count_t newSize);
};

}  // namespace griddyn
