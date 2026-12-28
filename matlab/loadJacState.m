% Copyright (c) 2017-2026, Lawrence Livermore National Security
% See the top-level NOTICE for additional details. All rights reserved.
% SPDX-License-Identifier: BSD-3-Clause

function [state, Jac, names] = loadJacState(filename)
%LOADJACSTATE Read an associated state, sparse Jacobian and names from HDF5.
[state, Jac, names] = readJacobianCapture(filename);
end
