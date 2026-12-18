/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

// headers
#include "GridPrimary.h"
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace griddyn {
// forward classes
class GridDynSimulation;
class Relay;
class Link;
class GridBus;
class Generator;
class Source;
class CoreObjectList;
class ListMaintainer;
class AGControl;

/** @brief class implementing a power system area
 the area class acts as a container for other primary objects including areas
it also acts as focal point for wide area controls such as AGC and can compute other functions and
statistics across a wide area
*/
class GridArea: public GridPrimary {
    friend class GridDynSimulation;
    friend class ListMaintainer;

  public:
    const ModelDescription& getModelDescription() const override;
    /** A scheduled transfer specification between two areas. Power is stored in MW. */
    struct InterAreaTransfer {
        index_t fromAreaID{0};  //!< User ID of the area exporting the scheduled power.
        index_t toAreaID{0};  //!< User ID of the area importing the scheduled power.
        std::string transferID;  //!< Identifier of this interchange schedule.
        double scheduledMW{0.0};  //!< Scheduled real-power transfer in MW.
        GridArea* fromArea{nullptr};  //!< Resolved pointer to the exporting area.
        GridArea* toArea{nullptr};  //!< Resolved pointer to the importing area.
    };

    /** @brief flags for area operations and control*/
    enum AreaFlags {
        REVERSE_CONVERGE = OBJECT_FLAG1,  //!< flag indicating that the area should do a
                                          //!< convergence/algebraic loop in reverse
        DIRECTION_OSCILLATE =
            OBJECT_FLAG2,  //!< flag indicating that the direction of iteration for convergence
        //!< functions should flip every time the function is called
    };

  private:
    std::vector<GridBus*> m_Buses;  //!< list of buses contained in a the area
    std::vector<Link*> m_Links;  //!< links completely inside the area
    std::vector<Link*> m_externalLinks;  //!< links going to other areas
    std::vector<GridArea*> m_GridAreas;  //!< list of the areas contained within the parent area
    std::vector<Relay*> m_Relays;  //!< list of relay objects

    std::vector<GridPrimary*> primaryObjects;  //!< list of all the primary objects in the area
    // this is done to break apart the headers
    std::unique_ptr<CoreObjectList> obList;  // a search index for object names

    // A switched-shunt control pass must avoid changing multiple discrete banks
    // against the same stale voltage solution. The root area owns this pass latch.
    bool switchedShuntAdjustmentClaimed = false;
    // Recheck a changed bank against the immediately following solved voltage
    // before allowing another controller to move.
    GridComponent* pendingSwitchedShuntAdjustment = nullptr;
    count_t maxPowerFlowAdjustmentsPerPass = 0;  //!< 0 allows all adjustment objects per pass
    count_t powerFlowAdjustmentsThisPass = 0;  //!< changed adjustment objects in the current pass

    std::vector<GridPrimary*> rootObjects;  //!< list of objects with roots
    std::vector<GridPrimary*> pFlowAdjustObjects;  //!< list of objects with power flow checks
    /** @brief storage location for shared_ptrs to griddyn
    the direct pointer to the object will get passed to the system but the ownership will be changed
    so it won't be deleted by the normal means this allows storage of shared_ptrs to modeled objects
    but also other objects that potentially act as storage containers, do periodic updates, generate
    alerts or interact with other simulations
    */
    std::vector<CoreObject*> objectHolder;  //!< storage location for shared pointers to an object

    // std::vector<Source *> signalsSources;    //!< sources for the area outputs

    std::unique_ptr<ListMaintainer> opObjectLists;  //!<
    double fTarget = 1.0;  //!<[puHz] a target frequency
    int masterBus = -1;  //!< the master bus for frequency calculations purposes
    std::optional<double> scheduledNetInterchangeMW;  //!< configured area net interchange [MW]
    std::optional<double> interchangeToleranceMW;  //!< configured interchange tolerance [MW]
    mutable GridBus* interchangeSlackBus = nullptr;  //!< area interchange slack bus
    std::optional<index_t> interchangeSlackBusUserID;
    std::optional<std::string> interchangeSlackBusName;
    std::vector<InterAreaTransfer> interAreaTransfers;
    AGControl* agcController = nullptr;  //!< one sampled controller per area

    void resolveInterchangeSlackBus() const noexcept;
    void resolveInterAreaTransfers();

  public:
    /** @brief the default constructor*/
    explicit GridArea(const std::string& objName = "area_$");
    /** @brief the default destructor*/
    virtual ~GridArea();

    /** Claim the root network's single switched-shunt action for this PF adjustment pass. */
    bool claimSwitchedShuntAdjustment(GridComponent* shunt);

    /** Respect any explicit adjustment cap and outstanding serial shunt move. */
    bool canCoordinateSwitchedShunts() const
    {
        return maxPowerFlowAdjustmentsPerPass == 0 && pendingSwitchedShuntAdjustment == nullptr;
    }

    /** Set an external area identifier and keep future generated IDs unique. */
    void setUserID(index_t newUserID);

    /** Set the scheduled net interchange in MW. A value of zero is a configured target. */
    void setScheduledNetInterchangeMW(double scheduledMW);
    /** Return the scheduled interchange if one has been configured. */
    std::optional<double> getScheduledNetInterchangeMW() const noexcept
    {
        return scheduledNetInterchangeMW;
    }
    /** Set the interchange tolerance in MW. A value of zero is a configured tolerance. */
    void setInterchangeToleranceMW(double toleranceMW);
    /** Return the interchange tolerance if one has been configured. */
    std::optional<double> getInterchangeToleranceMW() const noexcept
    {
        return interchangeToleranceMW;
    }
    /** Set the interchange slack bus by its GridDyn user ID; zero clears the reference. */
    void setInterchangeSlackBus(index_t busUserID);
    /** Set the interchange slack bus by its name. */
    void setInterchangeSlackBus(std::string_view busName);
    /** Return the resolved interchange slack bus, or nullptr if unset or unresolved. */
    GridBus* getInterchangeSlackBus() const noexcept
    {
        resolveInterchangeSlackBus();
        return interchangeSlackBus;
    }
    /** Store or replace a scheduled transfer record, identified by endpoints and transfer ID. */
    void setInterAreaTransfer(index_t fromAreaID,
                              index_t toAreaID,
                              std::string_view transferID,
                              double scheduledMW);
    /** Return the configured bilateral transfer specifications. */
    const std::vector<InterAreaTransfer>& getInterAreaTransfers() const noexcept
    {
        return interAreaTransfers;
    }

    virtual CoreObject* clone(CoreObject* obj = nullptr) const override;

    virtual void updateObjectLinkages(CoreObject* newRoot) override;
    // add components
    virtual void add(CoreObject* obj) override;
    /// Return the area's automatic generation controller, if assigned.
    AGControl* getAGControl() const noexcept { return agcController; }
    /** @brief add a bus to the area
    @param[in] bus  the bus to add
    @throw ObjectAddFailure on add failure typically duplicated names
    */
    virtual void add(GridBus* bus);
    /** @brief add a link to the area
    @param[in] lnk  the link to add
    @throw ObjectAddFailure on add failure typically duplicated names
    */
    virtual void add(Link* lnk);
    /** @brief add an area to the area
    @param[in] area  the area to add
    @throw ObjectAddFailure on add failure typically duplicated names
    */
    virtual void add(GridArea* area);
    /** @brief add a relay to the area
    @param[in] relay  the relay to add
   @throw ObjectAddFailure on add failure typically duplicated names
    */
    virtual void add(Relay* relay);

    // remove components
    virtual void remove(CoreObject* obj) override;
    /** @brief remove a bus from the area
    @param[in] bus  the bus to remove

    */
    virtual void remove(GridBus* bus);
    /** @brief remove a link from the area
    @param[in] lnk  the link to remove

    */
    virtual void remove(Link* lnk);
    /** @brief remove an area from the area
    @param[in] area  the area to remove

    */
    virtual void remove(GridArea* area);
    /** @brief remove a relay from the area
    @param[in] relay  the relay to remove
    */
    virtual void remove(Relay* relay);

    // get component models
    virtual GridBus* getBus(index_t index) const override;
    virtual Link* getLink(index_t index) const override;
    virtual GridArea* getArea(index_t index) const override;
    /// Return a child area by index, or nullptr if the index is invalid.
    GridArea* getGridArea(index_t index) const;
    virtual Relay* getRelay(index_t index) const override;
    /** @brief get a generator by index number
     this is kind of an ugly function but needed for some applications to search through all buses
    @param[in] index  the index of the generator to search for
    @return a point to the generator or nullptr
    */
    virtual Generator* getGen(index_t index);  //
    // dynInitializeB

    virtual void setOffsets(const SolverOffsets& newOffsets, const SolverMode& sMode) override;
    virtual void setOffset(index_t offset, const SolverMode& sMode) override;

    virtual StateSizes localStateSizes(const SolverMode& sMode) const override;

    virtual count_t localJacobianCount(const SolverMode& sMode) const override;

    virtual std::pair<count_t, count_t> LocalRootCount(const SolverMode& sMode) const override;

    virtual void loadStateSizes(const SolverMode& sMode) override;

    virtual void loadJacobianSizes(const SolverMode& sMode) override;

    virtual void loadRootSizes(const SolverMode& sMode) override;
    virtual void setRootOffset(index_t rootOffset, const SolverMode& sMode) override;

    /** @brief describe the owner of each dynamic root offset
     *
     * The returned entries are indexed by the global root offset used by the
     * solver.  This is intended for diagnostics when a solver reports a root
     * return without identifying the model that owns the root.
     */
    void getRootObjectNames(stringVec& rootNames, const SolverMode& sMode) const;

  protected:
    virtual void pFlowObjectInitializeA(CoreTime time0, std::uint32_t flags) override;
    virtual void pFlowObjectInitializeB() override;

    // dynInitializeB dynamics
    virtual void dynObjectInitializeA(CoreTime time0, std::uint32_t flags) override;
    virtual void dynObjectInitializeB(const IOdata& inputs,
                                      const IOdata& desiredOutput,
                                      IOdata& fieldSet) override;

  public:
    virtual void timestep(CoreTime time, const IOdata& inputs, const SolverMode& sMode) override;

    // TODO(phlpt): Implement this or remove it if angle updates are no longer used.
    /** @brief update the angles may be deprecated
    @param[in] time the time to update to
    */
    virtual void updateTheta(CoreTime time);

    // parameter set functions
    /// Set the residual evaluation thread count for this area and its child areas.
    void setResidualThreadCount(int threadCount);
    virtual void set(std::string_view param, std::string_view val) override;
    virtual void
        set(std::string_view param, double val, units::unit unitType = units::defunit) override;
    void setAll(std::string_view type,
                std::string_view param,
                double val,
                units::unit unitType = units::defunit) override;

    virtual double get(std::string_view param,
                       units::unit unitType = units::defunit) const override;
    virtual std::string getString(std::string_view param) const override;
    /** @brief determine if an object is already a member of the area
    @param[in] object  the object to check
    @return true if the object is a member false if not
    */
    virtual bool isMember(const CoreObject* object) const;
    // find components
    virtual CoreObject* find(std::string_view objName) const override;
    virtual CoreObject* getSubObject(std::string_view typeName, index_t num) const override;
    virtual CoreObject* findByUserID(std::string_view typeName, index_t searchID) const override;
    // solver functions

    virtual void alert(CoreObject* obj, int code) override;

    virtual void getStateName(stringVec& stNames,
                              const SolverMode& sMode,
                              const std::string& prefix = "") const override;
    virtual void preEx(const IOdata& inputs,
                       const StateData& stateDataValue,
                       const SolverMode& sMode) override;
    virtual void jacobianElements(const IOdata& inputs,
                                  const StateData& stateDataValue,
                                  MatrixData<double>& matrixDataValue,
                                  const IOlocs& inputLocs,
                                  const SolverMode& sMode) override;
    virtual void residual(const IOdata& inputs,
                          const StateData& stateDataValue,
                          double resid[],
                          const SolverMode& sMode) override;
    virtual void derivative(const IOdata& inputs,
                            const StateData& stateDataValue,
                            double deriv[],
                            const SolverMode& sMode) override;
    virtual void algebraicUpdate(const IOdata& inputs,
                                 const StateData& stateDataValue,
                                 double update[],
                                 const SolverMode& sMode,
                                 double alpha) override;

    virtual void delayedResidual(const IOdata& inputs,
                                 const StateData& stateDataValue,
                                 double resid[],
                                 const SolverMode& sMode) override;
    virtual void delayedDerivative(const IOdata& inputs,
                                   const StateData& stateDataValue,
                                   double deriv[],
                                   const SolverMode& sMode) override;
    virtual void delayedJacobian(const IOdata& inputs,
                                 const StateData& stateDataValue,
                                 MatrixData<double>& matrixDataValue,
                                 const IOlocs& inputLocs,
                                 const SolverMode& sMode) override;
    virtual void delayedAlgebraicUpdate(const IOdata& inputs,
                                        const StateData& stateDataValue,
                                        double update[],
                                        const SolverMode& sMode,
                                        double alpha) override;

    virtual ChangeCode
        powerFlowAdjust(const IOdata& inputs, std::uint32_t flags, CheckLevel level) override;
    virtual void pFlowCheck(std::vector<Violation>& violationVector) override;
    virtual void setState(CoreTime time,
                          const double state[],
                          const double dstateDt[],
                          const SolverMode& sMode) override;
    // for identifying which variables are algebraic vs differential
    virtual void getVariableType(double sdata[], const SolverMode& sMode) override;
    virtual void getTols(double tols[], const SolverMode& sMode) override;
    // dynamic simulation
    virtual void guessState(CoreTime time,
                            double state[],
                            double dstateDt[],
                            const SolverMode& sMode) override;

    /** @brief try to do a local converge on the solution
     to be replaced by the algebraic update function soon
    @param[in] time the time
    @param[in,out] state the system state
    @param[in,out] dstateDt the system state derivative
    @param[in] sMode  the SolverMode corresponding to the state
    @param[in]  mode the mode to do the convergence
    @param[in] tol  the tolerance to converge to

    */
    virtual void converge(CoreTime time,
                          double state[],
                          double dstateDt[],
                          const SolverMode& sMode,
                          ConvergeMode mode,
                          double tol) override;
    virtual void updateLocalCache() override;

    virtual void updateLocalCache(const IOdata& inputs,
                                  const StateData& stateDataValue,
                                  const SolverMode& sMode) override;

    virtual void reset(ResetLevels level) override;
    // root finding functions
    virtual void rootTest(const IOdata& inputs,
                          const StateData& stateDataValue,
                          double roots[],
                          const SolverMode& sMode) override;
    virtual void rootTrigger(CoreTime time,
                             const IOdata& inputs,
                             const std::vector<int>& rootMask,
                             const SolverMode& sMode) override;
    virtual ChangeCode rootCheck(const IOdata& inputs,
                                 const StateData& stateDataValue,
                                 const SolverMode& sMode,
                                 CheckLevel level) override;
    // grab information
    /** @brief get a vector of voltage from the attached buses
    @param[out] voltages the vector to put the bus voltages
    @param[in] start  the index into the vector V to start the voltage states from this area
    @return an index where the last value was placed
    */
    count_t getVoltage(std::vector<double>& voltages, index_t start = 0) const;
    /** @brief Get bus voltages converted using each bus's voltage base. */
    count_t
        getVoltage(std::vector<double>& voltages, units::unit outputUnits, index_t start = 0) const;
    /** @brief get a vector of voltage from the attached buses
    @param[out] voltages the vector to put the bus  voltages
    @param[in] state  the system state
    @param[in] sMode the SolverMode corresponding to the states
    @param[in] start  the index into the vector V to start the voltage states from this area
    @return an index where the last value was placed
    */
    count_t getVoltage(std::vector<double>& voltages,
                       const double state[],
                       const SolverMode& sMode,
                       index_t start = 0) const;
    /** @brief get a vector of angles from the attached buses
    @param[out] angles the vector to put the bus  angles
    @param[in] start  the index into the vector V to start the angle states from this area
    @return an index where the last value was placed
    */
    count_t getAngle(std::vector<double>& angles, index_t start = 0) const;

    /** @brief get a vector of frequencies from the attached buses
    @param[out] frequencies the vector to put the bus  angles
    @param[in] start  the index into the vector V to start the angle states from this area
    @return an index where the last value was placed
    */
    count_t getFreq(std::vector<double>& frequencies, index_t start = 0) const;

    /** @brief get a vector of angles from the attached buses
    @param[out] angles the vector to put the bus angles
    @param[in] state  the system state
    @param[in] sMode the SolverMode corresponding to the states
    @param[in] start  the index into the vector V to start the angle states from this area
    @return an index where the last value was placed
    */
    count_t getAngle(std::vector<double>& angles,
                     const double state[],
                     const SolverMode& sMode,
                     index_t start = 0) const;
    /** @brief get a vector of real power from the attached links
    @param[out] powers the vector to put the link real powers
    @param[in] start  the index into the vector V to start the real power values
    @param[in] busNumber the bus index of the link to pick off the powers
    @return an index where the last value was placed
    */
    count_t
        getLinkRealPower(std::vector<double>& powers, index_t start = 0, int busNumber = 1) const;
    /** @brief get a vector of reactive power from the attached links
    @param[out] powers the vector to put the link reactive powers
    @param[in] start  the index into the vector V to start the reactive power values
    @param[in]  busNumber the bus index of the link to pick off the powers
    @return an index where the last value was placed
    */
    count_t getLinkReactivePower(std::vector<double>& powers,
                                 index_t start = 0,
                                 int busNumber = 1) const;
    /** @brief get a vector of losses of the attached links
    @param[out] losses the vector to put the losses
    @param[in] start  the index into the vector V to start the angle states from this area
    @return an index where the last value was placed
    */
    count_t getLinkLoss(std::vector<double>& losses, index_t start = 0) const;
    /** @brief get a vector of generation power from the attached buses
    @param[out] powers the vector to put the bus real power from generators
    @param[in] start  the index into the vector A to start the generation power values from this
    area
    @return an index where the last value was placed
    */
    count_t getBusGenerationReal(std::vector<double>& powers, index_t start = 0) const;
    /** @brief get a vector of generation reactive power from the attached buses
    @param[out] powers the vector to put the bus reactive power from generators
    @param[in] start  the index into the vector A to start the generation power values from this
    area
    @return an index where the last value was placed
    */
    count_t getBusGenerationReactive(std::vector<double>& powers, index_t start = 0) const;
    /** @brief get a vector of bus load power from the attached buses
    @param[out] powers the vector to put the bus load real power from bus loads
    @param[in] start  the index into the vector A to start the load power values from this area
    @return an index where the last value was placed
    */
    count_t getBusLoadReal(std::vector<double>& powers, index_t start = 0) const;
    /** @brief get a vector of bus load reactive power from the attached buses
    @param[out] powers the vector to put the bus load reactive power from bus loads
    @param[in] start  the index into the vector A to start the load reactive power values from this
    area
    @return an index where the last value was placed
    */
    count_t getBusLoadReactive(std::vector<double>& powers, index_t start = 0) const;
    /** @brief get a vector of bus names
    @param[out] names the vector to put the bus names
    @param[in] start  the index into the vector nm to start the area bus names
    @return an index where the last value was placed
    */
    count_t getBusName(stringVec& names, index_t start = 0) const;
    /** @brief get a vector of link names
    @param[out] names the vector to put the link names
    @param[in] start  the index into the vector nm to start the area link names
    @return an index where the last value was placed
    */
    count_t getLinkName(stringVec& names, index_t start = 0) const;
    /** @brief get a vector of buses attached to the area links
    @param[out] names the vector to put the bus names
    @param[in] start  the index into the vector nm to start the area link names
    @param[in] busNumber  the side of the link to get the bus names for
    @return an index where the last value was placed
    */
    count_t getLinkBus(stringVec& names, index_t start = 0, int busNumber = 0) const;

    /** @brief get the total adjustable CapacityUp for the area within a certain time frame
    @param[in] time  the time within which to make the adjustment
    @return athe total adjustable capacity Up
    */
    double getAdjustableCapacityUp(CoreTime time = maxTime) const;
    /** @brief get the total adjustable Capacity Down for the area within a certain time frame
    @param[in] time  the time within which to make the adjustment
    @return athe total adjustable capacity Down
    */
    double getAdjustableCapacityDown(CoreTime time = maxTime) const;
    /** @brief get the total loss for contained links
    @return the total area loss
    */
    double getLoss() const;
    /** @brief get the total area real generation
    @return the total area real generation
    */
    double getGenerationReal() const;
    /** @brief get the total area reactive generation
    @return the total area reactive Generation
    */
    double getGenerationReactive() const;
    /** @brief get the total area real load power
    @return the real GridLoad power for the area
    */
    double getLoadReal() const;
    /** @brief get the total area reactive load power
    @return the reactive GridLoad power for the area
    */
    double getLoadReactive() const;
    /** @brief get the average angle for the area
    @return the average angle
    */
    double getAvgAngle() const;
    /** @brief get the average angle for the area
    @param[in] stateDataValue the state data
    @param[in] sMode the SolverMode corresponding to the state data
    @return the average angle
    */
    double getAvgAngle(const StateData& stateDataValue, const SolverMode& sMode) const;

    /** @brief get the average frequency for the area
    @return the average frequency
    */
    double getAvgFreq() const;

    /** @brief get the total tie line flows into/out of the area
    @return the total tie line flows
    */
    double getTieFlowReal() const;
    /** Return sum of boundary-end real-power flows, positive outward, in system pu. */
    double getBoundaryTieFlowReal() const;
    /** Return real-power flow from this area to the specified area, in pu on system base. */
    double getTieFlowReal(index_t areaUserID) const;
    /** Return the scheduled transfer from this area to the specified area, in pu on system base,
     *  or kNullVal when no schedule is configured for the pair. */
    double getScheduledTieFlowReal(index_t areaUserID) const;
    /** Mark voltage state locations for enabled buses, links, and subareas.
     * @param[in,out] vStates Array indexed by solver state location. Voltage states are set to 2.
     * @param[in] sMode Solver mode used to locate voltage states.
     */
    void getVoltageStates(double vStates[], const SolverMode& sMode) const;
    /// Mark the solver locations representing bus and link voltage angles.
    void getAngleStates(double aStates[], const SolverMode& sMode) const;
    /// Return the angle of the area reference bus, using the parent's reference if necessary.
    double getMasterAngle(const StateData& stateDataValue, const SolverMode& sMode) const;
    virtual void updateFlags(bool dynOnly = false) override;
    /** @brief  get a vector of all the buses of the area
    @param[out] busVector  a vector of buses
    @param[in] start  the index to start placing the bus pointers
    @return the total number of buses placed start+busCount
    */
    count_t getBusVector(std::vector<GridBus*>& busVector, index_t start = 0) const;

    /** @brief  get a vector of all the links of the area
    @param[out] linkVector  a vector of links
    @param[in] start  the index to start placing the link pointers
    @return the total number of links placed start+busCount
    */
    count_t getLinkVector(std::vector<Link*>& linkVector, index_t start = 0) const;

  private:
    static std::atomic<count_t> areaCounter;  //!< basic counter for the areas to compute an id

    template<class X>
    friend void addObject(GridArea* area, X* obj, std::vector<X*>& objVector);

    template<class X>
    friend void removeObject(GridArea* area, X* obj, std::vector<X*>& objVector);
};

/** @brief find the matching area in a different tree
  searches a cloned object tree to find the corresponding bus
@param[in] area  the area to search for
@param[in] src  the existing parent object
@param[in] sec  the desired parent object tree
@return a pointer to an area on the second tree that matches the area based on name and location
*/
GridArea* getMatchingGridArea(GridArea* area, GridPrimary* src, GridPrimary* sec);

}  // namespace griddyn
