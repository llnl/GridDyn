function mpc = matpower_dcline
mpc.version = '2';
mpc.baseMVA = 50;
mpc.bus = [
    1 3  0  0 0 0 1 1 0 230 1 1.2 0.8;
    2 1 30  5 0 0 1 1 0 230 1 1.2 0.8;
    3 1 20 20 0 0 1 1 0 230 1 1.2 0.8;
];
mpc.gen = [1 50 0 200 -200 1 50 1 200 0];
mpc.branch = [
    1 2 0 0.1 0 0 0 0 0 0 1 -360 360;
    1 3 0 0.1 0 0 0 0 0 0 1 -360 360;
];
% The optional cost matrix precedes the actual DC line matrix.
mpc.dclinecost = [2 0 0 2 1 0; 2 0 0 2 1 0; 2 0 0 2 1 0];
% fbus tbus status Pf Pt Qf Qt Vf Vt Pmin Pmax QminF QmaxF QminT QmaxT loss0 loss1
mpc.dcline = [
    1 2 0 55  0 0 0 1 1.15  0 80 -80 80   -80 80 2 0.10 % out of service
    1, 2, 1, 20, 0, 3, 0, 1, 1.02, ...
    0, 80, 3, 3, -Inf, Inf, 2, 0.10;
    1 3 1 -10 0 0 0 1 1.15 -80 80   0  0    -5  5 2 0.05];
