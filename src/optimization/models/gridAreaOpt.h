/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

// headers

#include "../gridOptObjects.h"
#include "core/CoreObjectList.h"
#include <string>
#include <vector>
// forward classes

namespace griddyn {
class GridBusOpt;
class GridLinkOpt;
class GridRelayOpt;

class GridArea;

/// Optimization wrapper for a network area and its constituent objects.
class GridAreaOpt: public GridOptObject {
  public:
    const ModelDescription& getModelDescription() const override;
    using GridOptObject::set;

  protected:
    /// Child optimization areas.
    std::vector<GridAreaOpt*> areaList;
    /// Bus optimization objects in the area.
    std::vector<GridBusOpt*> busList;
    /// Link optimization objects in the area.
    std::vector<GridLinkOpt*> linkList;
    /// Relay optimization objects in the area.
    std::vector<GridRelayOpt*> relayList;

    /// All optimization objects contained in the area.
    std::vector<GridOptObject*> objectList;
    /// Underlying simulation area.
    GridArea* area = nullptr;

    /// Search index for contained optimization object names.
    CoreObjectList optObList;  // a search index for object names
  public:
    /// Construct an optimization object with the supplied object name.
    GridAreaOpt(const std::string& objName = "");
    /// Construct the optimization wrapper for the supplied network object and name.
    GridAreaOpt(CoreObject* obj, const std::string& objName = "");
    ~GridAreaOpt();

    virtual CoreObject* clone(CoreObject* obj = nullptr) const override;
    CoreObject* sourceObject() const override;
    // add components

    void add(CoreObject* obj) override;
    /// Add a child optimization area.
    void add(GridAreaOpt* areaObj);
    /// Add a bus optimization object.
    void add(GridBusOpt* bus);
    /// Add a link optimization object.
    void add(GridLinkOpt* lnk);
    /// Add a relay optimization object.
    void add(GridRelayOpt* relay);

    // remove components
    void remove(CoreObject* obj) override;
    /// Remove a child optimization area.
    void remove(GridAreaOpt* areaObj);
    /// Remove a bus optimization object.
    void remove(GridBusOpt* bus);
    /// Remove a link optimization object.
    void remove(GridLinkOpt* lnk);
    /// Remove a relay optimization object.
    void remove(GridRelayOpt* relay);

    virtual void dynObjectInitializeA(std::uint32_t flags) override;
    virtual void loadSizes(const OptimizationMode& oMode) override;
    virtual void setValues(const OptimizationData& optimizationData,
                           const OptimizationMode& oMode) override;
    // for saving the state
    virtual void guessState(double time, double val[], const OptimizationMode& oMode) override;
    virtual void getTols(double tols[], const OptimizationMode& oMode) override;
    virtual void getVariableType(double sdata[], const OptimizationMode& oMode) override;

    virtual void valueBounds(double time,
                             double upperLimit[],
                             double lowerLimit[],
                             const OptimizationMode& oMode) override;

    virtual void linearObj(const OptimizationData& optimizationData,
                           vectData<double>& linObj,
                           const OptimizationMode& oMode) override;
    virtual void quadraticObj(const OptimizationData& optimizationData,
                              vectData<double>& linObj,
                              vectData<double>& quadObj,
                              const OptimizationMode& oMode) override;

    virtual double objValue(const OptimizationData& optimizationData,
                            const OptimizationMode& oMode) override;
    virtual void gradient(const OptimizationData& optimizationData,
                          double deriv[],
                          const OptimizationMode& oMode) override;
    virtual void jacobianElements(const OptimizationData& optimizationData,
                                  MatrixData<double>& matrixDataRef,
                                  const OptimizationMode& oMode) override;
    virtual void getConstraints(const OptimizationData& optimizationData,
                                MatrixData<double>& cons,
                                double upperLimit[],
                                double lowerLimit[],
                                const OptimizationMode& oMode) override;
    virtual void constraintValue(const OptimizationData& optimizationData,
                                 double cVals[],
                                 const OptimizationMode& oMode) override;
    virtual void constraintJacobianElements(const OptimizationData& optimizationData,
                                            MatrixData<double>& matrixDataRef,
                                            const OptimizationMode& oMode) override;

    virtual void getObjectiveNames(stringVec& objectiveNames,
                                   const OptimizationMode& oMode,
                                   const std::string& prefix = "") override;

    virtual void disable() override;
    // parameter set functions
    virtual void setOffsets(const OptimizationOffsets& newOffsets,
                            const OptimizationMode& oMode) override;
    virtual void
        setOffset(index_t offset, index_t constraintOffset, const OptimizationMode& oMode) override;

    /// Set a parameter on the area members matching the supplied type.
    virtual void setAll(const std::string& type,
                        const std::string& param,
                        double val,
                        units::unit unitType = units::defunit);
    virtual void
        set(std::string_view param, double val, units::unit unitType = units::defunit) override;
    // parameter get functions
    virtual double get(std::string_view param,
                       units::unit unitType = units::defunit) const override;

    /// Check whether an object belongs to this area.
    virtual bool isMember(CoreObject* obj) const;
    // find components

    virtual CoreObject* find(std::string_view objName) const override;
    virtual CoreObject* getSubObject(std::string_view typeName, index_t num) const override;
    virtual CoreObject* findByUserID(std::string_view typeName, index_t searchID) const override;

    virtual GridOptObject* getBus(index_t index) const override;
    virtual GridOptObject* getArea(index_t index) const override;
    /// Return a child optimization area by index.
    GridOptObject* getGridArea(index_t index) const { return getArea(index); }
    virtual GridOptObject* getRelay(index_t index) const override;
    virtual GridOptObject* getLink(index_t index) const override;

  protected:
};

/// Find the corresponding optimization area in another object hierarchy.
GridAreaOpt* getMatchingArea(GridAreaOpt* area, GridOptObject* src, GridOptObject* sec);

}  // namespace griddyn
