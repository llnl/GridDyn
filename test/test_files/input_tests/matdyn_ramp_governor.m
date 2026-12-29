function [gen,exc,gov,freq,stepsize,stoptime] = matdyn_ramp_governor
freq = 60;
stepsize = 0.01;
stoptime = 1;
gen = [1 1 2 3.0 0.05 0.3 0.2];
exc = [];
% gen  K   T1  T2   T3   Pup  Pdown  Pmax Pmin
gov = [1  12  0.4 0.15 0.2  0.10 -0.04 0.75 0.10];
