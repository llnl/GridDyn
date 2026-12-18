/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../Load.h"
#include <string>
#include <vector>
namespace griddyn {
class GridBus;
namespace loads {
    /// Phase selection or phase representation used by three-phase power queries.
    enum class PhaseType {
        ABC,
        PNZ,
    };
    /** Three phase load is a base object for supporting 3-phase constant power loads includes a few
conversions to positive sequence values.
*/
    class ThreePhaseLoad: public GridLoad {
      public:
        const ModelDescription& getModelDescription() const override;
        /// Flags controlling three-phase load behavior.
        enum ThreePhaseLoadFlags {
            USE_ABS_ANGLE = OBJECT_FLAG5,
            THREE_PHASE_OUTPUT = OBJECT_FLAG6,
            THREE_PHASE_INPUT = OBJECT_FLAG7,
        };

      private:
        double Pa = 0.0;  //!<[pu] A Phase real power
        double Pb = 0.0;  //!<[pu] B Phase real power
        double Pc = 0.0;  //!<[pu] C Phase real power
        double Qa = 0.0;  //!<[pu] A Phase reactive power
        double Qb = 0.0;  //!<[pu] B Phase reactive power
        double Qc = 0.0;  //!<[pu] C Phase reactive power
        double multiplier = 1.0;  //!< phase multiplier for amplifying current inputs
      public:
        /// Construct a load model with the supplied object name.
        explicit ThreePhaseLoad(const std::string& objName = "load_$");
        /// Construct a named load with the supplied real and reactive power.
        ThreePhaseLoad(double realPower,
                       double reactivePower,
                       const std::string& objName = "load_$");

        virtual CoreObject* clone(CoreObject* obj = nullptr) const override;

        virtual void pFlowObjectInitializeA(CoreTime time0, std::uint32_t flags) override;

        virtual void set(std::string_view param, std::string_view val) override;
        virtual void
            set(std::string_view param, double val, units::unit unitType = units::defunit) override;
        virtual void setFlag(std::string_view flag, bool val = true) override;

        virtual double get(std::string_view param,
                           units::unit unitType = units::defunit) const override;

        /** set the real output power with the specified units
    @param[in] level the real power output setting
    @param[in] unitType the units on the real power
    */
        virtual void setLoad(double level, units::unit unitType = units::defunit) override;
        /** set the real and reactive output power with the specified units
    @param[in] Plevel the real power output setting
    @param[in] Qlevel the reactive power output setting
    @param[in] unitType the units on the real power
    */
        virtual void
            setLoad(double Plevel, double Qlevel, units::unit unitType = units::defunit) override;
        // for saving the state
        /// Evaluate real power by phase using the supplied solver state.
        virtual IOdata getRealPower3Phase(const IOdata& inputs,
                                          const StateData& sD,
                                          const SolverMode& sMode,
                                          PhaseType type = PhaseType::ABC) const;
        /// Evaluate reactive power by phase using the supplied solver state.
        virtual IOdata getReactivePower3Phase(const IOdata& inputs,
                                              const StateData& sD,
                                              const SolverMode& sMode,
                                              PhaseType type = PhaseType::ABC) const;
        /** Return real power consumption for the selected phases.
         * @param[in] V Bus voltages supplied by the caller.
         * @param[in] type Phases selected for the result.
         * @return The per-phase power values.
         */
        virtual IOdata getRealPower3Phase(const IOdata& V, PhaseType type = PhaseType::ABC) const;
        /** Return reactive power consumption for the selected phases.
         * @param[in] V Bus voltages supplied by the caller.
         * @param[in] type Phases selected for the result.
         * @return The per-phase power values.
         */
        virtual IOdata getReactivePower3Phase(const IOdata& V,
                                              PhaseType type = PhaseType::ABC) const;
        /// Return real power by phase from the current model state.
        virtual IOdata getRealPower3Phase(PhaseType type = PhaseType::ABC) const;
        /// Return reactive power by phase from the current model state.
        virtual IOdata getReactivePower3Phase(PhaseType type = PhaseType::ABC) const;

        /// Set the phase A real power.
        void setPa(double val);
        /// Set the phase B real power.
        void setPb(double val);
        /// Set the phase C real power.
        void setPc(double val);
        /// Set the phase A reactive power.
        void setQa(double val);
        /// Set the phase B reactive power.
        void setQb(double val);
        /// Set the phase C reactive power.
        void setQc(double val);

        virtual const std::vector<stringVec>& inputNames() const override;
        virtual const std::vector<stringVec>& outputNames() const override;

      private:
        double getBaseAngle() const;
    };
}  // namespace loads
}  // namespace griddyn
