% Copyright (c) 2017, Lawrence Livermore National Security
% See the top-level NOTICE for additional details. All rights reserved.
% SPDX-License-Identifier: BSD-3-Clause

file='C:\Users\top1\Documents\codeProjects\transmission\gridDyn\loadModels\rampLoad.cpp';

fid=fopen(file,'r');
c=fread(fid,'char=>char');
fclose(fid);
c=c';

ret=getDoubleSet('rampLoad',c);
