% Copyright (c) 2017-2026, Lawrence Livermore National Security
% See the top-level NOTICE for additional details. All rights reserved.
% SPDX-License-Identifier: BSD-3-Clause

function [state, Jac, names] = loadJacState(filename)
%LOADJACSTATE Use the shared MATLAB HDF5 capture reader.
addpath(fullfile(fileparts(mfilename('fullpath')), '..', '..', 'matlab'));
[state, Jac, names] = readJacobianCapture(filename);
end
