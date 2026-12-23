/*
 * Copyright (c) 2014-2026, Lawrence Livermore National Security
 * See the top-level NOTICE for additional details. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include "../common/MapParam.h"
#include "../common/def.h"
#include "../equations/Equation.h"
#include "../timeintegrators/TimeIntegrator.h"
#include "mpi.h"
#include <fstream>
#include <string>

enum OdeError { ODE_FAILED };
namespace griddyn::paradae {
/// Equation, time integrator, and output settings for one ParaDAE simulation.
class ODEProblem {
    Equation* equation;
    TimeIntegrator* TI;
    std::string output_filename;
    std::ofstream* output;

    MPI_Comm comm;
    int mpi_rank;
    bool print_solution;
    bool print_all_iter_solution;

  public:
    /// Set up an initially empty problem on the supplied MPI communicator.
    ODEProblem(MPI_Comm comm_);
    ~ODEProblem();
    /// Load the equation and integration interval from the parameter map.
    void SetEquation(const MapParam& param);
    /// Set the equation and its initial time, final time, and requested step count.
    void SetEquation(Equation* equation_, Real t0, Real Tmax, int Nsteps);
    void SetTimeIntegrator(const MapParam& param);
    /// Configure the solution output stream from the parameter map and optional filename.
    void SetOutputFile(const MapParam& param, std::string file = "");
    /// Return the number of continuous state variables in the equation.
    inline int GetM() { return equation->GetM(); };
    /// Return the equation associated with the problem.
    inline Equation* GetEq() { return equation; };
    /// Return the currently selected time integrator.
    inline TimeIntegrator* GetTI() { return TI; };
    /// Return the stream used for solution output.
    inline std::ofstream* GetOutput() { return output; };
    /// Return the configured solution output filename.
    inline std::string GetOutputFilename() { return output_filename; };
    /// Return the MPI communicator used by the problem.
    inline MPI_Comm GetComm() { return comm; };
    /// Check whether solution output is enabled.
    inline bool PrintSolution() { return print_solution; };
    /// Check whether solution output is enabled for every iteration.
    inline bool PrintAllITERSolution() { return print_all_iter_solution; };
};
}  // namespace griddyn::paradae
