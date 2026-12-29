function [gen,exc,gov,freq,stepsize,stoptime] = matdyn_identifier_parsing
% Numeric prefixes and placeholder values exercise the legacy conversions.
freq = 50Hz;
stepsize = 0.01s;
stoptime = 1s;
gen = [
    1 2 2 1.2 0.02 0.14 0.14;
    1 1 1 2.4 0.01 0.14 0.14;
    1 1 1 5.7 0.02 0.14 0.14;
];
exc = [
    1e0  50gain  0.05 1.0 0.95 DEFAULT 1 0.014 1.55 -1.7 1.7;
    1.5  999     0.05 1.0 0.95 0.04    1 0.014 1.55 -1.7 1.7;
    1x   999     0.05 1.0 0.95 0.04    1 0.014 1.55 -1.7 1.7;
    Inf  999     0.05 1.0 0.95 0.04    1 0.014 1.55 -1.7 1.7;
    1e40 999     0.05 1.0 0.95 0.04    1 0.014 1.55 -1.7 1.7;
    1    999;
];
gov = [
    1.5 999   0.10 0.20 0.30 0.40 0.50 2 0;
    1x  999   0.10 0.20 0.30 0.40 0.50 2 0;
    9   999   0.10 0.20 0.30 0.40 0.50 2 0;
];
