/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "GridSecondary.h"
#include <string>

namespace griddyn {
class GridBus;

/** @brief Base load component implementing a constant-power load.
 * @ingroup gd_network
 */
class GridLoad: public GridSecondary {
  public:
    /** flags used in the load object*/
    enum LoadFlags {
        USE_POWER_FACTOR_FLAG =
            OBJECT_FLAG1,  //!< flag instructing the load to use a power factor to compute Q
    };
    static std::atomic<count_t> loadCount;  //!< counter for automatic load id's
  protected:
    double P = 0.0;  //!< [pu] real component of the load (constant Power)
    double Q = 0.0;  //!< [pu] imaginary component of the load (constant Power)
    model_parameter pfq = 0.0;  //!< power factor multiply  sqrt((1-pf*pf)/pf*pf)
    bool fixedShunt = false;  //!< true for a fixed shunt imported from a power-flow case
  public:
    /** constructor which takes the object name*/
    explicit GridLoad(const std::string& objName = "load_$");
    /** alternate constructor taking p and q values in addition to the name
    @param[in] realPower the real power consumption of the load
    @param[in] reactivePower the reactive power consumption of the load
    @param[in] objName the name of the load object*/
    GridLoad(double realPower, double reactivePower, const std::string& objName = "load_$");

    virtual CoreObject* clone(CoreObject* obj = nullptr) const override;
    const ModelDescription& getModelDescription() const override;

    virtual void set(std::string_view param, std::string_view val) override;
    virtual void
        set(std::string_view param, double val, units::unit unitType = units::defunit) override;
    virtual void setFlag(std::string_view flag, bool val = true) override;

    /** Mark this load as a fixed shunt, which is not part of an IEELAL load template. */
    void setFixedShunt(bool val = true) { fixedShunt = val; }
    /// Check whether the load represents a fixed shunt.
    bool isFixedShunt() const { return fixedShunt; }

    virtual double get(std::string_view param,
                       units::unit unitType = units::defunit) const override;

    /** set the real output power with the specified units
    @param[in] level the real power output setting
    @param[in] unitType the units on the real power
      */
    virtual void setLoad(double level, units::unit unitType = units::defunit);
    /** set the real and reactive output power with the specified units
    @param[in] plevel the real power output setting
    @param[in] qlevel the reactive power output setting
    @param[in] unitType the units on the real power
    */
    virtual void setLoad(double plevel, double qlevel, units::unit unitType = units::defunit);

    virtual double getRealPower(const IOdata& inputs,
                                const StateData& sD,
                                const SolverMode& sMode) const override;
    virtual double getReactivePower(const IOdata& inputs,
                                    const StateData& sD,
                                    const SolverMode& sMode) const override;
    /** get the real output power that based on the given voltage
    @param[in] V the bus voltage
    @return the real power consumed by the load*/
    virtual double getRealPower(double V) const;
    /** get the reactive output power that based on the given voltage
    @param[in] V the bus voltage
    @return the reactive power consumed by the load*/
    virtual double getReactivePower(double V) const;
    virtual double getRealPower() const override;
    virtual double getReactivePower() const override;  // for saving the state

    count_t outputDependencyCount(index_t num, const SolverMode& sMode) const override;

  protected:
    // little helper functions to do some calculations
    /** Convert power using this load's system bases. */
    double convertPower(double value, units::unit sourceUnit, units::unit targetUnit) const;
    /** update the power factor ratio*/
    void updatepfq();
    /** check if the pfq is valid*/
    void checkpfq();
    // getters for the actual property values
    /** get the real power output*/
    double getP() const { return P; }
    /** get the reactive power output*/
    double getQ() const { return Q; }

    // setters for the actual load values
    /** set the real power consumption*/
    void setP(double newP);
    /** set the reactive power consumption*/
    void setQ(double newQ);
    /** check if there was a change in the load around a fault and if so notify the bus*/
    void checkFaultChange();
    /** Use the default half-cycle update period for sampled protection latches.
    @details Loads whose reference model evaluates hysteresis or minimum-hold latches once per
    integration step sample them through updateA at a fixed period during dynamic simulation.
    A period set by the user through "period", "updateperiod", or "updaterate" is kept.*/
    void useDefaultLatchUpdatePeriod();

  private:
    /** due some additional work required by the constructor*/
    void constructionHelper();
};

}  // namespace griddyn
