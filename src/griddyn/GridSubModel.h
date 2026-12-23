/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "GridComponent.h"
#include <string>

namespace griddyn {
/** @brief Base class for models that are components of other models.
 *
 * Submodels, such as exciters and governors, contain many of the differential equations in
 * GridDyn. They support a flexible signal interface and use the common initialization and solver
 * callbacks.
 * @ingroup gd_dynamics
 */
class GridSubModel: public GridComponent {
  protected:
    double m_output = 0.0;  //!< storage location for the current output
  public:
    const ModelDescription& getModelDescription() const override;
    void set(std::string_view param, std::string_view val) override;
    void set(std::string_view param, double val, units::unit unitType = units::defunit) override;
    /** @brief default constructor*/
    explicit GridSubModel(const std::string& objName = "submodel_#");

    virtual void pFlowInitializeA(CoreTime time, std::uint32_t flags) override final;

    virtual void pFlowInitializeB() override final;

    virtual void dynInitializeA(CoreTime time, std::uint32_t flags) override final;

    virtual void dynInitializeB(const IOdata& inputs,
                                const IOdata& desiredOutput,
                                IOdata& fieldSet) override final;

    /** Supply an initialization target for one output of a shared submodel.
     *
     * Most submodels do not need this hook and return false. Multi-output
     * controllers such as IEEEG1 use it to collect the initialized mechanical
     * powers of generators which consume outputs owned by another generator.
     */
    virtual bool setOutputInitializationTarget(index_t outputIndex, double target);

    virtual double get(std::string_view param,
                       units::unit unitType = units::defunit) const override;
};

}  // namespace griddyn
