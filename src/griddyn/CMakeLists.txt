# ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
#
# Copyright (c) 2014-2026, Lawrence Livermore National Security
# See the top-level NOTICE for additional details. All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause
#
# ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

set(genmodel_headers
    ControllerSignals.h
    GenModel.h
    genmodels/GenModelCSVGN1.h
    genmodels/GenModelClassical.h
    genmodels/GenModel3.h
    genmodels/GenModel4.h
    genmodels/GenModel5.h
    genmodels/GenModel5type2.h
    genmodels/GenModel5type3.h
    genmodels/GenModel6.h
    genmodels/GenModel6type2.h
    genmodels/GenModelGENROU.h
    genmodels/GenModelGENROE.h
    genmodels/GenModelGENSAE.h
    genmodels/GenModelGENSAL.h
    genmodels/GenModelGENTPJ.h
    genmodels/GenModelGENTPF.h
    genmodels/GenModel8.h
    genmodels/GenModelInverter.h
    genmodels/otherGenModels.h
)

set(genmodel_sources
    ${genmodel_headers}
    genmodels/GeneratorControllerSignals.cpp
    genmodels/GenModel.cpp
    genmodels/GenModelCSVGN1.cpp
    genmodels/GenModelClassical.cpp
    genmodels/GenModel3.cpp
    genmodels/GenModel4.cpp
    genmodels/GenModel5.cpp
    genmodels/GenModel5type2.cpp
    genmodels/GenModel5type3.cpp
    genmodels/GenModel6.cpp
    genmodels/GenModel6type2.cpp
    genmodels/GenModelGENROU.cpp
    genmodels/GenModelGENROE.cpp
    genmodels/GenModelGENSAE.cpp
    genmodels/GenModelGENSAL.cpp
    genmodels/GenModelGENTPJ.cpp
    genmodels/GenModel8.cpp
    genmodels/GenModelInverter.cpp
)

set(generator_headers
    Generator.h
    ControlSignalRouting.h
    BlockDynamics.h
    SignalMath.h
    ExcitationLimiter.h
    limiters/LimiterDynamics.h
    limiters/ExcitationLimiterMNLEX2.h
    limiters/ExcitationLimiterOEL3C.h
    limiters/ExcitationLimiterOEL4C.h
    limiters/ExcitationLimiterUEL1.h
    limiters/ExcitationLimiterUEL2C.h
    generators/VariableGenerator.h
    generators/IsocController.h
    generators/DynamicGenerator.h
    generators/Shaft5.h
    VoltageCompensator.h
    voltagecompensators/VoltageCompensatorIeeeVC.h
    generators/RenewableGenerator.h
    renewables/RenewableComponent.h
    renewables/GridFormingConverter.h
    renewables/DistributedConverter.h
    renewables/REGCA1.h
    renewables/EPCGEN.h
    renewables/REGCP1.h
    renewables/REECA1.h
    renewables/REECA1E.h
    renewables/REECA1G.h
    renewables/REECB1.h
    renewables/REECC1.h
    renewables/REPCA1.h
    renewables/REPCB.h
    renewables/WT4G1.h
    renewables/WT4E1.h
    renewables/WT3G1.h
    renewables/WT3E1.h
    renewables/WTDTA1.h
    renewables/WTDS.h
    renewables/WTARA1.h
    renewables/WTPTA1.h
    renewables/WTTQA1.h
)

set(generator_sources
    ${generator_headers}
    generators/Generator.cpp
    generators/VariableGenerator.cpp
    generators/IsocController.cpp
    generators/DynamicGenerator.cpp
    generators/Shaft5.cpp
    VoltageCompensator.cpp
    voltagecompensators/VoltageCompensatorIeeeVC.cpp
    limiters/ExcitationLimiter.cpp
    limiters/ExcitationLimiterMNLEX2.cpp
    limiters/ExcitationLimiterOEL3C.cpp
    limiters/ExcitationLimiterOEL4C.cpp
    limiters/ExcitationLimiterUEL1.cpp
    limiters/ExcitationLimiterUEL2C.cpp
    generators/RenewableGenerator.cpp
    renewables/GridFormingConverter.cpp
    renewables/DistributedConverter.cpp
    renewables/REGCA1.cpp
    renewables/EPCGEN.cpp
    renewables/REGCP1.cpp
    renewables/REECA1.cpp
    renewables/REECA1E.cpp
    renewables/REECA1G.cpp
    renewables/REECB1.cpp
    renewables/REECC1.cpp
    renewables/REPCA1.cpp
    renewables/REPCB.cpp
    renewables/WT4G1.cpp
    renewables/WT4E1.cpp
    renewables/WT3G1.cpp
    renewables/WT3E1.cpp
    renewables/WTDTA1.cpp
    renewables/WTDS.cpp
    renewables/WTARA1.cpp
    renewables/WTPTA1.cpp
    renewables/WTTQA1.cpp
)

set(gridSource_headers
    Source.h
    sources/sourceTypes.h
    sources/RampSource.h
    sources/FileSource.h
    sources/RandomSource.h
    sources/PulseSource.h
    sources/SineSource.h
    sources/FunctionSource.h
    sources/CommSource.h
    sources/BlockSource.h
    sources/GrabberSource.h
)

set(gridSource_sources
    ${gridSource_headers}
    sources/Source.cpp
    sources/RampSource.cpp
    sources/FileSource.cpp
    sources/RandomSource.cpp
    sources/PulseSource.cpp
    sources/SineSource.cpp
    sources/FunctionSource.cpp
    sources/CommSource.cpp
    sources/BlockSource.cpp
    sources/GrabberSource.cpp
)

set(exciter_headers
    Exciter.h
    Stabilizer.h
    stabilizers/StabilizerIEEEST.h
    stabilizers/StabilizerLimits.h
    stabilizers/StabilizerIee2st.h
    stabilizers/StabilizerPss2a.h
    stabilizers/StabilizerPss2b.h
    stabilizers/StabilizerStab2a.h
    stabilizers/StabilizerStab1.h
    stabilizers/StabilizerStab3.h
    stabilizers/StabilizerST2CUT.h
    exciters/ExciterDC1A.h
    exciters/ExciterDC2A.h
    exciters/ExciterAC7B.h
    exciters/ExciterAC8B.h
    exciters/ExciterESAC8B.h
    exciters/ExciterESST1A.h
    exciters/ExciterESST2A.h
    exciters/ExciterESST3A.h
    exciters/ExciterESST4B.h
    exciters/ExciterEXPIC1.h
    exciters/ExciterSaturation.h
    exciters/ExciterSignalHelper.h
    exciters/StaticExciterRectifier.h
    exciters/ExciterEXAC1.h
    exciters/ExciterLegacyVariants.h
    exciters/ExciterESAC1A.h
    exciters/ExciterESAC2A.h
    exciters/ExciterESAC5A.h
    exciters/ExciterESAC6A.h
    exciters/ExciterEXAC2.h
    exciters/ExciterEXAC4.h
    exciters/ExciterEXST1.h
    exciters/ExciterIEEEtype1.h
    exciters/ExciterIEEEtype2.h
    exciters/ExciterIEEET3.h
    exciters/ExciterIEEEX1.h
    exciters/ExciterBlockDynamics.h
    exciters/ExciterIEEEX2.h
    exciters/ExciterIEEX2A.h
    exciters/ExciterAC3.h
    exciters/ExciterEXAC3.h
    exciters/ExciterESAC3A.h
    exciters/ExciterEXST3.h
    exciters/ExciterRheostat.h
    exciters/ExciterIEEET4.h
    exciters/ExciterIEEEX4.h
    exciters/ExciterEXDC4.h
    exciters/ExciterST5B.h
    exciters/ExciterURST5T.h
    exciters/ExciterEXDC1.h
    exciters/ExciterST6B.h
    exciters/ExciterST7B.h
    exciters/ExciterST7C.h
    exciters/ExciterESST7B.h
    exciters/StaticExciterDynamics.h
    exciters/ExciterIEEET5.h
    exciters/ExciterIEET5A.h
    exciters/ExciterCompound.h
    exciters/ExciterIEEEX3.h
    exciters/ExciterEXST2.h
    exciters/ExciterEXST2A.h
    exciters/ExciterSEXS.h
    exciters/ExciterSCRX.h
)

set(exciter_sources
    ${exciter_headers}
    exciters/Exciter.cpp
    exciters/ExciterDC1A.cpp
    exciters/ExciterDC2A.cpp
    exciters/ExciterAC7B.cpp
    exciters/ExciterAC8B.cpp
    exciters/ExciterESAC8B.cpp
    exciters/ExciterESST1A.cpp
    exciters/ExciterESST2A.cpp
    exciters/ExciterESST3A.cpp
    exciters/ExciterESST4B.cpp
    exciters/ExciterEXPIC1.cpp
    exciters/StaticExciterRectifier.cpp
    exciters/ExciterEXAC1.cpp
    exciters/ExciterLegacyVariants.cpp
    exciters/ExciterESAC1A.cpp
    exciters/ExciterESAC2A.cpp
    exciters/ExciterESAC5A.cpp
    exciters/ExciterESAC6A.cpp
    exciters/ExciterEXAC2.cpp
    exciters/ExciterEXAC4.cpp
    exciters/ExciterEXST1.cpp
    exciters/ExciterIEEEtype1.cpp
    exciters/ExciterIEEEtype2.cpp
    exciters/ExciterIEEET3.cpp
    exciters/ExciterIEEEX1.cpp
    exciters/ExciterIEEEX2.cpp
    exciters/ExciterAC3.cpp
    exciters/ExciterEXST3.cpp
    exciters/ExciterRheostat.cpp
    exciters/ExciterST5B.cpp
    exciters/ExciterEXDC1.cpp
    exciters/ExciterST6B.cpp
    exciters/ExciterST7B.cpp
    exciters/ExciterIEEET5.cpp
    exciters/ExciterCompound.cpp
    exciters/ExciterSEXS.cpp
    exciters/ExciterSaturation.cpp
    exciters/ExciterSCRX.cpp
    stabilizers/Stabilizer.cpp
    stabilizers/StabilizerIEEEST.cpp
    stabilizers/StabilizerIee2st.cpp
    stabilizers/StabilizerPss2a.cpp
    stabilizers/StabilizerPss2b.cpp
    stabilizers/StabilizerStab2a.cpp
    stabilizers/StabilizerStab1.cpp
    stabilizers/StabilizerStab3.cpp
    stabilizers/StabilizerST2CUT.cpp
)

set(gov_headers
    Governor.h
    governors/GovernorTypes.h
    governors/GovernorHydro.h
    governors/GovernorHygov.h
    governors/GovernorHygovDB.h
    governors/GovernorHygov4.h
    governors/GovernorTG2.h
    governors/GovernorTgov1Variants.h
    governors/GovernorGgov1.h
    governors/GovernorGast.h
    governors/GovernorGPWSCC.h
    governors/GovernorIeeeG1.h
    governors/GovernorWsieg1.h
    governors/GovernorWehgov.h
    governors/GovernorBlockDynamics.h
    governors/GovernorTgov3.h
    governors/GovernorGast2A.h
    governors/GovernorIeeeG2.h
    governors/GovernorIeeeG3.h
    governors/GovernorWpidHy.h
    governors/GovernorSignalHelper.h
    governors/GovernorIeeeSimple.h
    governors/GovernorReheat.h
    governors/GovernorSteamNR.h
    governors/GovernorSteamTCSR.h
    governors/GovernorTgov1.h
)

set(gov_sources
    ${gov_headers}
    governors/Governor.cpp
    governors/GovernorHydro.cpp
    governors/GovernorHygov.cpp
    governors/GovernorHygovDB.cpp
    governors/GovernorHygov4.cpp
    governors/GovernorTG2.cpp
    governors/GovernorTgov1Variants.cpp
    governors/GovernorGgov1.cpp
    governors/GovernorGast.cpp
    governors/GovernorGPWSCC.cpp
    governors/GovernorIeeeG1.cpp
    governors/GovernorWsieg1.cpp
    governors/GovernorWehgov.cpp
    governors/GovernorTgov3.cpp
    governors/GovernorGast2A.cpp
    governors/GovernorIeeeG2.cpp
    governors/GovernorIeeeG3.cpp
    governors/GovernorWpidHy.cpp
    governors/GovernorIeeeSimple.cpp
    governors/GovernorReheat.cpp
    governors/GovernorSteamNR.cpp
    governors/GovernorSteamTCSR.cpp
    governors/GovernorTgov1.cpp
)

set(block_headers
    Block.h
    blocks/IntegralBlock.h
    blocks/DeadbandBlock.h
    blocks/DelayBlock.h
    blocks/NullBlock.h
    blocks/PidBlock.h
    blocks/ControlBlock.h
    blocks/DerivativeBlock.h
    blocks/FunctionBlock.h
    blocks/LutBlock.h
    blocks/TransferFunctionBlock.h
    blocks/BlockSequence.h
    blocks/FilteredDerivativeBlock.h
    blocks/ValueLimiter.h
    blocks/RampLimiter.h
    blocks/blockLibrary.h
)

set(block_sources
    ${block_headers}
    blocks/Block.cpp
    blocks/IntegralBlock.cpp
    blocks/DeadbandBlock.cpp
    blocks/DelayBlock.cpp
    blocks/NullBlock.cpp
    blocks/PidBlock.cpp
    blocks/ControlBlock.cpp
    blocks/DerivativeBlock.cpp
    blocks/FunctionBlock.cpp
    blocks/LutBlock.cpp
    blocks/LeadLagBlock.cpp
    blocks/TransferFunctionBlock.cpp
    blocks/FilteredDerivativeBlock.cpp
    blocks/BlockSequence.cpp
    blocks/ValueLimiter.cpp
    blocks/RampLimiter.cpp
)

set(submodel_sources ${genmodel_sources} ${exciter_sources} ${gov_sources} ${gridSource_sources}
                     ${block_sources}
)

set(load_headers
    Load.h
    loads/RampLoad.h
    loads/ExponentialLoad.h
    loads/SourceLoad.h
    loads/FileLoad.h
    loads/FDepLoad.h
    loads/MotorLoad.h
    loads/MotorLoad3.h
    loads/MotorLoad5.h
    loads/MotorLoadDQ.h
    loads/CIMLoad.h
    loads/ImportedInductionMotor.h
    loads/MotorProtectionGroups.h
    loads/WECCMotor3.h
    loads/MotorDLoad.h
    loads/ElectronicLoad.h
    loads/GridLabDLoad.h
    loads/IEELLoad.h
    loads/IEELParameters.h
    loads/LoadFactory.h
    loads/LoadTemplateAdapters.h
    loads/WSCCLoad.h
    loads/WSCCParameters.h
    loads/Svd.h
    loads/AggregateLoad.h
    loads/CompositeLoad.h
    loads/ZipLoad.h
    loads/FrequencySensitiveLoad.h
    loads/ThreePhaseLoad.h
    loads/ShuntTD.h
)

set(load_sources
    ${load_headers}
    loads/Load.cpp
    loads/RampLoad.cpp
    loads/FileLoad.cpp
    loads/MotorLoad.cpp
    loads/MotorLoad3.cpp
    loads/MotorLoad5.cpp
    loads/MotorLoadDQ.cpp
    loads/CIMLoad.cpp
    loads/ImportedInductionMotor.cpp
    loads/MotorProtectionGroups.cpp
    loads/WECCMotor3.cpp
    loads/MotorDLoad.cpp
    loads/ElectronicLoad.cpp
    loads/ApproximatingLoad.cpp
    loads/ExponentialLoad.cpp
    loads/FDepLoad.cpp
    loads/AggregateLoad.cpp
    loads/CompositeLoad.cpp
    loads/SourceLoad.cpp
    loads/ZipLoad.cpp
    loads/IEELLoad.cpp
    loads/LoadTemplateAdapters.cpp
    loads/WSCCLoad.cpp
    loads/Svd.cpp
    loads/ThreePhaseLoad.cpp
    loads/FrequencySensitiveLoad.cpp
    loads/GridLabDLoad.cpp
    loads/ShuntTD.cpp
)

set(link_headers
    links/DcLink.h
    links/RawDcLine.h
    links/LccDcLine.h
    links/AcDcConverter.h
    links/VSCShunt.h
    links/AdjustableTransformer.h
    Link.h
    links/Subsystem.h
    links/Hvdc.h
    links/ZBreaker.h
    links/LongLine.h
    links/AcLine.h
    links/ThreeWindingTransformer.h
)

set(link_sources
    ${link_headers}
    links/Link.cpp
    links/AdjustableTransformer.cpp
    links/DcLink.cpp
    links/RawDcLine.cpp
    links/LccDcLine.cpp
    links/AcDcConverter.cpp
    links/VSCShunt.cpp
    links/Subsystem.cpp
    links/Hvdc.cpp
    links/ZBreaker.cpp
    links/LongLine.cpp
    links/AcLine.cpp
    links/ThreeWindingTransformer.cpp
)

set(simulation_headers
    simulation/Contingency.h
    simulation/Continuation.h
    GridDynSimulation.h
    simulation/GridSimulation.h
    simulation/Diagnostics.h
    simulation/PowerFlowErrorRecovery.h
    simulation/DynamicInitialConditionRecovery.h
    simulation/FaultResetRecovery.h
    simulation/GridDynActions.h
    simulation/GridDynSimulationFileOps.h
)

set(simulation_sources
    ${simulation_headers}
    simulation/gridDynContinuation.cpp
    simulation/GridDynSimulation.cpp
    simulation/GridDynSimulationActions.cpp
    simulation/Contingency.cpp
    simulation/gridDynPowerFlow.cpp
    simulation/gridDynDynamic.cpp
    simulation/GridSimulation.cpp
    simulation/GridDynActions.cpp
    simulation/GridDynSimulationFileOps.cpp
    simulation/Diagnostics.cpp
    simulation/PowerFlowErrorRecovery.cpp
    simulation/DynamicInitialConditionRecovery.cpp
    simulation/FaultResetRecovery.cpp
    simulation/gridDynContingency.cpp
)

set(solver_headers
    solvers/SolverInterface.h
    solvers/SundialsInterface.h
    solvers/IdaInterface.h
    solvers/KinsolInterface.h
    solvers/BasicSolver.h
    solvers/SundialsMatrixData.h
    solvers/BasicOdeSolver.h
    solvers/SolverMode.hpp
)

set(solver_sources
    ${solver_headers}
    solvers/IdaInterface.cpp
    solvers/KinsolInterface.cpp
    solvers/SolverInterface.cpp
    solvers/BasicSolver.cpp
    solvers/SundialsMatrixData.cpp
    solvers/sundialsMatrixDataDense.cpp
    solvers/sundialsMatrixDataSparseRow.cpp
    solvers/sundialsMatrixDataSparseColumn.cpp
    solvers/SundialsInterface.cpp
    solvers/BasicOdeSolver.cpp
)

if(GRIDDYN_ENABLE_CVODE)
    list(APPEND solver_sources solvers/CvodeInterface.cpp solvers/CvodeInterface.h)

    list(APPEND solver_headers solvers/CvodeInterface.h)

endif(GRIDDYN_ENABLE_CVODE)

if(GRIDDYN_ENABLE_ARKODE)
    list(APPEND solver_sources solvers/ArkodeInterface.cpp solvers/ArkodeInterface.h)

    list(APPEND solver_headers solvers/ArkodeInterface.h)
endif(GRIDDYN_ENABLE_ARKODE)

set(core_headers
    GridComponent.h
    GridPrimary.h
    GridSecondary.h
    GridSubModel.h
    GridComponentHelperClasses.h
    NumericEstimationFunctions.h
    gridDynDefinitions.hpp
    OffsetTable.h
    gridDynVersion.hpp
)

set(core_sources
    ${core_headers}
    GridComponent.cpp
    GridPrimary.cpp
    GridSecondary.cpp
    GridSubModel.cpp
    GridComponentHelperClasses.cpp
    NumericEstimationFunctions.cpp
    OffsetTable.cpp
)

set(primary_headers
    GridBus.h
    GridArea.h
    primary/DcBus.h
    allGridDynObjects.h
    primary/BusControls.h
    primary/ListMaintainer.h
    primary/InfiniteBus.h
    primary/AcBus.h
    primary/DcBusControls.h
)

set(primary_sources
    ${primary_headers}
    primary/GridBus.cpp
    primary/GridArea.cpp
    primary/DcBus.cpp
    primary/InfiniteBus.cpp
    primary/BusControls.cpp
    primary/DcBusControls.cpp
    primary/AcBus.cpp
    primary/ListMaintainer.cpp
)

set(event_headers
    events/Event.h
    events/EventAdapters.h
    events/EventQueue.h
    events/EventInterface.hpp
    events/ReversibleEvent.h
    events/ParameterOperator.h
    events/Player.h
    events/InterpolatingPlayer.h
    events/CompoundEvent.h
    events/CompoundEventPlayer.h
)

set(event_sources
    ${event_headers}
    events/Event.cpp
    events/EventAdapters.cpp
    events/EventQueue.cpp
    events/Player.cpp
    events/InterpolatingPlayer.cpp
    events/CompoundEvent.cpp
    events/CompoundEventPlayer.cpp
    events/ReversibleEvent.cpp
    events/ParameterOperator.cpp
)
set(measurement_headers
    measurement/GridGrabbers.h
    measurement/ObjectGrabbers.h
    measurement/Collector.h
    measurement/Recorder.h
    measurement/StateGrabber.h
    measurement/Condition.h
    measurement/GrabberSet.h
    measurement/GrabberInterpreter.hpp
    measurement/GrabberUnitConversion.hpp
    measurement/MeasurementExpression.hpp
    measurement/MeasurementMath.hpp
)

set(measurement_sources
    ${measurement_headers}
    measurement/Recorder.cpp
    measurement/GridGrabbers.cpp
    measurement/GrabberInterpreter.cpp
    measurement/stateGrabbers.cpp
    measurement/StateVectorGrabber.cpp
    measurement/Condition.cpp
    measurement/ObjectGrabbers.cpp
    measurement/CompoundCondition.cpp
    measurement/Collector.cpp
    measurement/GrabberSet.cpp
)

set(comm_headers
    comms/CommMessage.h
    comms/Communicator.h
    comms/CommunicationsCore.h
    comms/SchedulerMessage.h
    comms/ControlMessage.h
    comms/CommManager.h
)

set(comm_sources
    ${comm_headers}
    comms/CommMessage.cpp
    comms/Communicator.cpp
    comms/CommunicationsCore.cpp
    comms/SchedulerMessage.cpp
    comms/ControlMessage.cpp
    comms/CommManager.cpp
)

set(relay_headers
    relays/DGProtectionRelay.h
    Relay.h
    relays/ZonalRelay.h
    relays/LoadRelay.h
    relays/BusRelay.h
    relays/Fuse.h
    relays/TimeOverCurrentRelay.h
    relays/Breaker.h
    relays/Sensor.h
    relays/BusMeasurementSensor.h
    relays/COISensor.h
    relays/DifferentialRelay.h
    relays/ControlRelay.h
    relays/Pmu.h
)

set(relay_sources
    ${relay_headers}
    relays/DGProtectionRelay.cpp
    relays/Relay.cpp
    relays/ZonalRelay.cpp
    relays/LoadRelay.cpp
    relays/BusRelay.cpp
    relays/Fuse.cpp
    relays/TimeOverCurrentRelay.cpp
    relays/Breaker.cpp
    relays/Sensor.cpp
    relays/BusMeasurementSensor.cpp
    relays/COISensor.cpp
    relays/DifferentialRelay.cpp
    relays/ControlRelay.cpp
    relays/Pmu.cpp
)

set(controller_headers
    controllers/SchedulerInfo.h
    controllers/Scheduler.h
    controllers/ReserveDispatcher.h
    controllers/AGControl.h
    controllers/ControlSystem.h
    controllers/Dispatcher.h
)

set(controller_sources
    ${controller_headers}
    controllers/Scheduler.cpp
    controllers/schedulerRamp.cpp
    controllers/schedulerReg.cpp
    controllers/ReserveDispatcher.cpp
    controllers/ControlSystem.cpp
    controllers/AGControl.cpp
    controllers/Dispatcher.cpp
)

set(sublibrary_files
    ${event_sources}
    ${measurement_sources}
    ${griddynIO_sources}
    ${gridSource_sources}
    ${controller_sources}
    ${comm_sources}
    ${solver_sources}
)

set(model_files ${relay_sources} ${submodel_sources} ${load_sources} ${link_sources}
                ${generator_sources}
)

set(header_files
    ${exciter_headers}
    ${gov_headers}
    ${block_headers}
    ${gridSource_headers}
    ${core_headers}
    ${primary_headers}
    ${link_headers}
    ${solver_headers}
    ${controller_headers}
    ${comm_headers}
    ${event_headers}
    ${measurement_headers}
    ${gridDynIO_headers}
    ${simulation_headers}
    ${submodel_headers}
    ${load_headers}
    ${relay_headers}
    ${generator_headers}
)

add_library(
    griddyn STATIC ${simulation_sources} ${model_files} ${core_sources} ${primary_sources}
                   ${sublibrary_files}
)

if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
    # GCC can report a false positive in libstdc++ while instantiating Cereal's polymorphic map
    # update. Keep the suppression limited to the GridDyn sources that instantiate those messages.
    set_source_files_properties(
        relays/Sensor.cpp
        relays/Pmu.cpp
        relays/ControlRelay.cpp
        sources/CommSource.cpp
        controllers/Scheduler.cpp
        controllers/schedulerRamp.cpp
        controllers/schedulerReg.cpp
        comms/SchedulerMessage.cpp
        comms/ControlMessage.cpp
        PROPERTIES COMPILE_OPTIONS -Wno-null-dereference
    )
endif()

target_include_directories(
    griddyn
    PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
           # TODO is this right?
           $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)

target_include_directories(
    griddyn
    # TODO: revisit whether this broad ThirdParty include path is still needed.
    SYSTEM PRIVATE $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/ThirdParty>
)

target_link_libraries(griddyn PUBLIC coreObjects)

target_link_libraries(griddyn PUBLIC SUNDIALS::SUNDIALS)
target_link_libraries(griddyn PUBLIC coupling_static_lib)
target_link_libraries(griddyn PUBLIC pugixml::pugixml)
if(GRIDDYN_ENABLE_KLU)
    if(KLU_INCLUDE_DIR)
        target_include_directories(griddyn PRIVATE ${KLU_INCLUDE_DIR})
    endif()

    if(GRIDDYN_SUITESPARSE_LOCAL_BUILD)
        target_link_libraries(griddyn PUBLIC klu)
    else()
        target_link_libraries(griddyn PUBLIC SuiteSparse::klu)
    endif()

endif(GRIDDYN_ENABLE_KLU)

source_group("loads" FILES ${load_sources})
source_group("exciters" FILES ${exciter_sources})
source_group("governors" FILES ${gov_sources})
source_group("genmodels" FILES ${genmodel_sources})
source_group("links" FILES ${link_sources})
source_group("events" FILES ${event_sources})
source_group("measurement" FILES ${measurement_sources})
source_group("generators" FILES ${generator_sources})
source_group("sources" FILES ${gridSource_sources})
source_group("simulation" FILES ${simulation_sources})
source_group("core" FILES ${core_sources})
source_group("primary" FILES ${primary_sources})
source_group("relays" FILES ${relay_sources})
source_group("comms" FILES ${comm_sources})
source_group("controllers" FILES ${controller_sources})
source_group("blocks" FILES ${block_sources})
source_group("solvers" FILES ${solver_sources})

# create a griddyn-config.h file for program options
configure_file(
    ${PROJECT_SOURCE_DIR}/config/griddyn-config.h.in ${CONFIGURE_TARGET_LOCATION}/griddyn-config.h
)
install(FILES ${CONFIGURE_TARGET_LOCATION}/griddyn-config.h
        DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/griddyn COMPONENT headers
)
