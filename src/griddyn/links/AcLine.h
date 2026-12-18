/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../Link.h"
#include <string>
namespace griddyn {
#define APPROXIMATION_LEVELS (9)

/** class defining some computed information for links*/
class LinkComputed {
  public:
    double cosTheta1 = 0.0;  //!<  cos theta1
    double cosTheta2 = 0.0;  //!<  cos theta2
    double sinTheta1 = 0.0;  //!<  sin theta1
    double sinTheta2 = 0.0;  //!<  sin theta2
    double Vmx = 0.0;  //!< computed parameter
};

/** @brief structure containing information on the partial derivatives for the the link
the seqID is also the index of the state data it was calculated from*/
struct LinkPartialDerivatives {
    double dP1dv1 =
        0.0;  //!< Derivative of terminal 1 real power with respect to terminal 1 voltage.
    double dP1dt1 = 0.0;  //!< Derivative of terminal 1 real power with respect to terminal 1 angle.
    double dQ1dv1 =
        0.0;  //!< Derivative of terminal 1 reactive power with respect to terminal 1 voltage.
    double dQ1dt1 =
        0.0;  //!< Derivative of terminal 1 reactive power with respect to terminal 1 angle.
    double dQ1dv2 =
        0.0;  //!< Derivative of terminal 1 reactive power with respect to terminal 2 voltage.
    double dP1dv2 =
        0.0;  //!< Derivative of terminal 1 real power with respect to terminal 2 voltage.
    double dP1dt2 = 0.0;  //!< Derivative of terminal 1 real power with respect to terminal 2 angle.
    double dQ1dt2 =
        0.0;  //!< Derivative of terminal 1 reactive power with respect to terminal 2 angle.

    double dP2dv1 =
        0.0;  //!< Derivative of terminal 2 real power with respect to terminal 1 voltage.
    double dP2dt1 = 0.0;  //!< Derivative of terminal 2 real power with respect to terminal 1 angle.
    double dQ2dv1 =
        0.0;  //!< Derivative of terminal 2 reactive power with respect to terminal 1 voltage.
    double dQ2dt1 =
        0.0;  //!< Derivative of terminal 2 reactive power with respect to terminal 1 angle.
    double dQ2dv2 =
        0.0;  //!< Derivative of terminal 2 reactive power with respect to terminal 2 voltage.
    double dP2dv2 =
        0.0;  //!< Derivative of terminal 2 real power with respect to terminal 2 voltage.
    double dP2dt2 = 0.0;  //!< Derivative of terminal 2 real power with respect to terminal 2 angle.
    double dQ2dt2 =
        0.0;  //!< Derivative of terminal 2 reactive power with respect to terminal 2 angle.
    index_t seqID = 0;  //!< Evaluation sequence used to validate the cached derivatives.
};

/** @brief the class that links multiple nodes(buses) together
*  the base class for objects which connect other objects mainly buses
it implements the basic transmission model

Each link has a disconnect switch at the "from" bus and the "to" bus
*/
class AcLine: public Link {
  public:
    const ModelDescription& getModelDescription() const override;
    /// Flags specific to AC line and transformer behavior.
    enum AcLineFlags {
        // indicator that the angle slipped past 90 degree on a test
        ANGLE_SLIP_ON_TEST = OBJECT_FLAG10,
    };

  protected:
    model_parameter mp_B1{0.0};  //!< [pu] total shunt susceptance at terminal 1
    model_parameter mp_G1{0.0};  //!< [pu] total shunt conductance at terminal 1
    model_parameter mp_B2{0.0};  //!< [pu] total shunt susceptance at terminal 2
    model_parameter mp_G2{0.0};  //!< [pu] total shunt conductance at terminal 2
    model_parameter fault{-1.0};  //!< fault location along the line keep at <0 for no fault
    double g{0.0};  //!< [pu] per unit conductance (calculated parameter)
    double b{0.0};  //!< [pu] per unit susceptance (calculated parameter)
    model_parameter tap{1.0};  //!< tap position, neutral t = 1;
    model_parameter tapAngle{0.0};  //!< [deg] phase angle for phase shifting transformer

    model_parameter minAngle{-kPI / 2.0};  //!< the minimum angle of the link can handle
    model_parameter maxAngle =
        kPI / 2.0;  //!< the maximum angle the link can handle--related to rating
    model_parameter length{0.0};  //!< [km] transmission line length
    model_parameter r{0.0};  //!< [pu] per unit resistance
    model_parameter x{0.00000001};  //!< [pu] per unit reactance
    LinkInfo constLinkInfo;  //!< holder for static link bus information
    LinkComputed linkComp;  //!< holder for some computed information
    LinkPartialDerivatives LinkDeriv;  //!< holder for computed derivative information
    LinkComputed constLinkComp;  //!< holder for some computed information

    LinkFlows constLinkFlows;  //!< holder for previous steady state link flows

    /// Type of the selected AC line calculation member function.
    using glMP = void (AcLine::*)();
    glMP flowCalc[APPROXIMATION_LEVELS];  //!< function pointers to power flow calculations
    glMP derivCalc[APPROXIMATION_LEVELS];  //!< function objects to the derivative calculations

  public:
    /** @brief default constructor*/
    explicit AcLine(const std::string& objName = "acline_$");
    /** @brief constructor specifying the real and imaginary part of the impedance
    @param[in] rP  the real impedance in pu ohm
    @param[in] xP  the reactance in pu Ohm
    @param[in] objName the name of the link
    */
    AcLine(double rP, double xP, const std::string& objName = "acline_$");
    /** @brief virtual destructor*/

    virtual CoreObject* clone(CoreObject* obj = nullptr) const override;

    /** @brief get the current tap value
     * @return the tap value
     */
    double getTap() const { return tap; }
    /** @brief get the current tap angle value
     * @return the tap angle value
     */
    double getTapAngle() const { return tapAngle; }

    void disable() override;
    /** @brief allow the real power flow to be fixed by adjusting the properties of one bus or
    another performs the calculations necessary to get the power at the measureTerminal to be a
    certain value
    @param[in] power  the desired real power flow as measured by measureTerminal
    @param[in] measureTerminal  the measure terminal-either a terminal number (1 or higher) or a
    busID,  1 by default
    @param[in] fixedTerminal -the terminal that doesn't change (terminal number or busID) if 0 both
    are changed or 1 is selected based on busTypes
    @param[in] unitType -- the units related to power
    @return 0 for success, some other number for failure
    */
    virtual int fixRealPower(double power,
                             id_type_t measureTerminal,
                             id_type_t fixedTerminal = 0,
                             units::unit unitType = units::defunit) override;

    /** @brief allow the power flow to be fixed by adjusting the properties of one bus or another
     performs the calculations necessary to get the power at the measureTerminal to be a certain
    value
    @param[in] rPower  the desired real power flow as measured by measureTerminal
    @param[in] qPower  the desired reactive power flow as measured by measureTerminal
    @param[in] measureTerminal  the measure terminal-either a terminal number (1 or higher) or a
    busID,  1 by default
    @param[in] fixedTerminal -the terminal that doesn't change (terminal number or busID) if 0 both
    are changed or 1 is selected based on busTypes
    @param[in] unitType -- the units related to power
    @return 0 for success, some other number for failure
    */
    virtual int fixPower(double rPower,
                         double qPower,
                         id_type_t measureTerminal,
                         id_type_t fixedTerminal = 0,
                         units::unit unitType = units::defunit) override;

    /** @brief check for any violations of link limits or other factors based on power flow results
     checks things like the maximum angle,  power flow /current limits based on ratings and a few
    other things
    @param[out] violationVector --a list of all the violations any new violations get added to the
    result
    */
    virtual void pFlowCheck(std::vector<Violation>& violationVector) override;
    virtual ChangeCode
        powerFlowAdjust(const IOdata& inputs, std::uint32_t flags, CheckLevel level) override;
    virtual void pFlowObjectInitializeB() override;
    virtual void updateLocalCache() override;
    virtual void updateLocalCache(const IOdata& inputs,
                                  const StateData& stateData,
                                  const SolverMode& sMode) override;

    virtual void timestep(CoreTime time, const IOdata& inputs, const SolverMode& sMode) override;
    /** @brief do a quick update  (may be deprecated)
     * @return the power transfer
     */
    virtual double quickupdateP() override;

    using Link::getAngle;
    virtual double getAngle(const double state[], const SolverMode& sMode) const override;

    virtual double get(std::string_view param,
                       units::unit unitType = units::defunit) const override;
    virtual void set(std::string_view param, std::string_view val) override;
    virtual void
        set(std::string_view param, double val, units::unit unitType = units::defunit) override;

    /** @brief check if two buses should be merged and the line effects ignored
     */
    virtual void checkMerge() override;

    // for computing all the Jacobian elements at once
    using Link::ioPartialDerivatives;
    virtual void ioPartialDerivatives(id_type_t busId,
                                      const StateData& sD,
                                      MatrixData<double>& matrixData,
                                      const IOlocs& inputLocs,
                                      const SolverMode& sMode) override;

    virtual void outputPartialDerivatives(const IOdata& inputs,
                                          const StateData& sD,
                                          MatrixData<double>& md,
                                          const SolverMode& sMode) override;
    virtual void outputPartialDerivatives(id_type_t busId,
                                          const StateData& sD,
                                          MatrixData<double>& matrixData,
                                          const SolverMode& sMode) override;
    virtual count_t outputDependencyCount(index_t num, const SolverMode& sMode) const override;
    virtual double getMaxTransfer() const override;
    // virtual void busResidual(index_t busId, const StateData&sD, double *Fp, double *Fq, const
    // SolverMode &sMode);
    virtual void setState(CoreTime time,
                          const double state[],
                          const double dstateDt[],
                          const SolverMode& sMode) override;

    virtual ChangeCode rootCheck(const IOdata& inputs,
                                 const StateData& stateData,
                                 const SolverMode& sMode,
                                 CheckLevel level) override;

    virtual bool testAndTrip(int tripLevel) override;

  protected:
    /// Return the per-unit shunt susceptance at terminal 1.
    double shuntB1() const { return mp_B1; }
    /// Return the per-unit shunt conductance at terminal 1.
    double shuntG1() const { return mp_G1; }
    /// Return the per-unit shunt susceptance at terminal 2.
    double shuntB2() const { return mp_B2; }
    /// Return the per-unit shunt conductance at terminal 2.
    double shuntG2() const { return mp_G2; }

    /// Recalculate series conductance and susceptance from the configured impedance.
    void setAdmit();
    // virtual void basePowerComp ();
    /** @brief calculations for fault conditions
     */
    void faultCalc();
    /** @brief full ac calculations
     */
    void fullCalc();
    /** @brief assumes r is small and can be ignored
     */
    void simplifiedCalc();
    /** @brief assumes there is no coupling between P -theta and V-Q
     */
    void decoupledCalc();
    /** @brief assumes the r is small and decoupled
     */
    void simplifiedDecoupledCalc();
    /** @brief assumes the angle is small
     */
    void smallAngleCalc();
    /** @brief assumes the angle is small and r is small
     */
    void smallAngleSimplifiedCalc();
    /** @brief small angle decoupled
     */
    void smallAngleDecoupledCalc();
    /** @brief linearizes computations around previous operating point
     */
    void linearCalc();
    /** @brief computes the values for nonConnected line
     */
    void swOpenCalc();
    /** @brief assumes r is small and the angle is small and the voltage is constant for real power
    computation and angle is constant for reactive power computation so there is no cross coupling
    between V and theta*/
    void fastDecoupledCalc();
    /** @brief  fault Derivative Calculations
     */
    void faultDeriv();
    /** @brief  full ac calculations for partial derivatives
     */
    void fullDeriv();
    /** @brief assumes r is small and can be ignored for partial derivatives
     */
    void simplifiedDeriv();
    /** @brief assumes there is no coupling between P -theta and V-Q for partial derivatives
     */
    void decoupledDeriv();
    /** @brief assumes the r is small and decoupled
     */
    void simplifiedDecoupledDeriv();
    /** @brief assumes the angle is small
     */
    void smallAngleDeriv();
    /** @brief small angle decoupled
     */
    void smallAngleDecoupledDeriv();
    /** @brief assumes the angle is small and r is small
     */
    void smallAngleSimplifiedDeriv();
    /** @brief linearizes computations around previous operating point
     */
    void linearDeriv();
    /** @brief assumes r is small and the angle is small and the voltage is constant for real power
    computation and angle is constant for reactive power computation so there is no cross coupling
    between V and theta for partial derivatives*/
    void fastDecoupledDeriv();
    /** @brief switch open derivatives*/
    void swOpenDeriv();
    /** @brief load information into the linkInfo structure*/
    void loadLinkInfo();
    /** @brief load information into the linkInfo structure
    @param[in] stateData  the state Data
    @param[in] sMode the corresponding solver Mode*/
    void loadLinkInfo(const StateData& stateData, const SolverMode& sMode);
    /** @brief load the approximation functions in the bizarrely defined array above*/
    void loadApproxFunctions();

    void switchChange(int switchNum) override;
};

}  // namespace griddyn
