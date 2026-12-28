/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

// Minimal FMI 2 binary used to exercise the symbol loader. Every entry point simply returns
// fmi2OK (0), fmi2GetVersion reports "2.0", and fmi2Instantiate returns a non-null handle.
// Define GRIDDYN_FMI2_OMIT_DOSTEP to leave out fmi2DoStep, a symbol the Co-Simulation interface
// requires, so tests can check the missing-symbol diagnostic.
// The prototypes from the FMI header are intentionally not included so the stub can use plain
// signatures; the loader only calls these through its own function types.

#if defined(_WIN32)
#    define GRIDDYN_FMI2_EXPORT extern "C" __declspec(dllexport)
#else
#    define GRIDDYN_FMI2_EXPORT extern "C" __attribute__((visibility("default")))
#endif

GRIDDYN_FMI2_EXPORT const char* fmi2GetVersion()
{
    return "2.0";
}

GRIDDYN_FMI2_EXPORT const char* fmi2GetTypesPlatform()
{
    return "default";
}

GRIDDYN_FMI2_EXPORT void* fmi2Instantiate()
{
    static int instance{0};
    return &instance;
}

#define GRIDDYN_FMI2_STUB(name)                                                                    \
    GRIDDYN_FMI2_EXPORT int name()                                                                 \
    {                                                                                              \
        return 0;                                                                                  \
    }

GRIDDYN_FMI2_STUB(fmi2SetDebugLogging)
GRIDDYN_FMI2_STUB(fmi2FreeInstance)
GRIDDYN_FMI2_STUB(fmi2SetupExperiment)
GRIDDYN_FMI2_STUB(fmi2EnterInitializationMode)
GRIDDYN_FMI2_STUB(fmi2ExitInitializationMode)
GRIDDYN_FMI2_STUB(fmi2Terminate)
GRIDDYN_FMI2_STUB(fmi2Reset)
GRIDDYN_FMI2_STUB(fmi2GetReal)
GRIDDYN_FMI2_STUB(fmi2GetInteger)
GRIDDYN_FMI2_STUB(fmi2GetBoolean)
GRIDDYN_FMI2_STUB(fmi2GetString)
GRIDDYN_FMI2_STUB(fmi2SetReal)
GRIDDYN_FMI2_STUB(fmi2SetInteger)
GRIDDYN_FMI2_STUB(fmi2SetBoolean)
GRIDDYN_FMI2_STUB(fmi2SetString)
GRIDDYN_FMI2_STUB(fmi2GetFMUstate)
GRIDDYN_FMI2_STUB(fmi2SetFMUstate)
GRIDDYN_FMI2_STUB(fmi2FreeFMUstate)
GRIDDYN_FMI2_STUB(fmi2SerializedFMUstateSize)
GRIDDYN_FMI2_STUB(fmi2SerializeFMUstate)
GRIDDYN_FMI2_STUB(fmi2DeSerializeFMUstate)
GRIDDYN_FMI2_STUB(fmi2GetDirectionalDerivative)
GRIDDYN_FMI2_STUB(fmi2EnterEventMode)
GRIDDYN_FMI2_STUB(fmi2NewDiscreteStates)
GRIDDYN_FMI2_STUB(fmi2EnterContinuousTimeMode)
GRIDDYN_FMI2_STUB(fmi2CompletedIntegratorStep)
GRIDDYN_FMI2_STUB(fmi2SetTime)
GRIDDYN_FMI2_STUB(fmi2SetContinuousStates)
GRIDDYN_FMI2_STUB(fmi2GetDerivatives)
GRIDDYN_FMI2_STUB(fmi2GetEventIndicators)
GRIDDYN_FMI2_STUB(fmi2GetContinuousStates)
GRIDDYN_FMI2_STUB(fmi2GetNominalsOfContinuousStates)
GRIDDYN_FMI2_STUB(fmi2SetRealInputDerivatives)
GRIDDYN_FMI2_STUB(fmi2GetRealOutputDerivatives)
#ifndef GRIDDYN_FMI2_OMIT_DOSTEP
GRIDDYN_FMI2_STUB(fmi2DoStep)
#endif
GRIDDYN_FMI2_STUB(fmi2CancelStep)
GRIDDYN_FMI2_STUB(fmi2GetStatus)
GRIDDYN_FMI2_STUB(fmi2GetRealStatus)
GRIDDYN_FMI2_STUB(fmi2GetIntegerStatus)
GRIDDYN_FMI2_STUB(fmi2GetBooleanStatus)
GRIDDYN_FMI2_STUB(fmi2GetStringStatus)

#undef GRIDDYN_FMI2_STUB
#undef GRIDDYN_FMI2_EXPORT
