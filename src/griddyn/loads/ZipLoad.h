/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../Load.h"
#include <string>

namespace griddyn {
/** primary load class supports 3 main types of loads  constant power, constant impedance, constant
current these loads should for the basis of most non dynamic load models following the ZIP model
Z-constant impedance, I-constant current, P- constant Power
*/
class ZipLoad: public GridLoad {
  public:
    const ModelDescription& getModelDescription() const override;
    /// Flags controlling the ZIP voltage conversion behavior.
    enum LoadFlags {
        CONVERT_TO_CONSTANT_IMPEDANCE = OBJECT_FLAG2,
        NO_PQVOLTAGE_LIMIT = OBJECT_FLAG3,
    };

  private:
    model_parameter Ip = 0.0;  //!< [pu] real current; (constant current)
    model_parameter Iq = 0.0;  //!< [pu] imaginary current (constant current)
    model_parameter Yp = 0.0;  //!< [pu] the impedance load in MW
    model_parameter Yq = 0.0;  //!< [pu]  the reactive impedance load in MVar
  protected:
    double Pout = 0.0;  //!<[puMW] the actual output power
    double Qout = 0.0;  //!<[puMVA] the actual output power
    // double Psched = 0.0;                            //!<[puMW] the scheduled output power

    double Vpqmin = 0.7;  //!< low voltage at which the PQ powers convert to an impedance type load
    double Vpqmax =
        1.3;  //!< upper voltage at which the PQ powers convert to an impedance type load
    /// Time of the last update.
    CoreTime lastTime = negTime;

  private:
    double trigVVlow =
        1.0 / (0.7 * 0.7);  //!< constant for conversion of PQ loads to constant impedance loads
    double trigVVhigh =
        1.0 / (1.3 * 1.3);  //!< constant for conversion of PQ loads to constant impedance loads
  public:
    /// Construct a load model with the supplied object name.
    explicit ZipLoad(const std::string& objName = "zip_$");
    /// Construct a named load with the supplied real and reactive power.
    ZipLoad(double realPower, double reactivePower, const std::string& objName = "zip_$");

    virtual CoreObject* clone(CoreObject* obj = nullptr) const override;
    virtual void pFlowObjectInitializeA(CoreTime time0, std::uint32_t flags) override;

    virtual void dynObjectInitializeA(CoreTime time0, std::uint32_t flags) override;

    virtual void timestep(CoreTime time, const IOdata& inputs, const SolverMode& sMode) override;

    virtual void set(std::string_view param, std::string_view val) override;
    virtual void
        set(std::string_view param, double val, units::unit unitType = units::defunit) override;
    virtual void setFlag(std::string_view flag, bool val = true) override;

    /** @brief Read a load parameter, including basevoltage/vbase in the requested units.
     * @details The ZIP family retains its legacy kV storage and default base-voltage units.
     * Explicit units are converted at the API boundary; derived load models retain kV storage.
     */
    virtual double get(std::string_view param,
                       units::unit unitType = units::defunit) const override;

    virtual void updateLocalCache(const IOdata& inputs,
                                  const StateData& stateData,
                                  const SolverMode& sMode) override;

    virtual void setState(CoreTime time,
                          const double state[],
                          const double dstateDt[],
                          const SolverMode& sMode) override;

    virtual void ioPartialDerivatives(const IOdata& inputs,
                                      const StateData& stateData,
                                      MatrixData<double>& matrixData,
                                      const IOlocs& inputLocs,
                                      const SolverMode& sMode) override;
    virtual void outputPartialDerivatives(const IOdata& inputs,
                                          const StateData& stateData,
                                          MatrixData<double>& matrixData,
                                          const SolverMode& sMode) override;
    virtual count_t outputDependencyCount(index_t num, const SolverMode& sMode) const override;

    virtual double getRealPower(const IOdata& inputs,
                                const StateData& stateData,
                                const SolverMode& sMode) const override;
    virtual double getReactivePower(const IOdata& inputs,
                                    const StateData& stateData,
                                    const SolverMode& sMode) const override;
    virtual double getRealPower(double V) const override;
    virtual double getReactivePower(double V) const override;
    virtual double getRealPower() const override;
    virtual double getReactivePower() const override;  // for saving the state

    /// Compare the operating flags and ZIP coefficients of two loads.
    friend bool compareLoad(ZipLoad* ld1, ZipLoad* ld2, bool printDiff);

  protected:
    // getters for the actual property values

    /// Return the constant-impedance real-power coefficient.
    double getYp() const { return Yp; }
    /// Return the constant-impedance reactive-power coefficient.
    double getYq() const { return Yq; }

    /// Return the constant-current real-power coefficient.
    double getIp() const { return Ip; }

    /// Return the constant-current reactive-power coefficient.
    double getIq() const { return Iq; }

    /// Return the equivalent load resistance.
    double getr() const;

    /// Return the equivalent load reactance.
    double getx() const;
    /// Convert an electrical quantity between units using the load bases.
    double convertElectrical(double value, units::unit from, units::unit to) const;

    /// Set the constant-impedance real-power coefficient.
    void setup(double newYp);

    /// Set the constant-impedance reactive-power coefficient.
    void setYq(double newYq);

    /// Set the constant-current real-power coefficient.
    void setIp(double newIp);

    /// Set the constant-current reactive-power coefficient.
    void setIq(double newIq);

    /// Set the equivalent load resistance.
    void setr(double newr);

    /// Set the equivalent load reactance.
    void setx(double newx);

    /** compute the voltage adjustment by min and max voltages*/
    double voltageAdjustment(double val, double voltage) const;
    /** get the Q from power factor*/
    double getQval() const;
};

bool compareLoad(ZipLoad* ld1, ZipLoad* ld2, bool printDiff = false);

}  // namespace griddyn
