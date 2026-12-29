function mpc = matdyn_ramp_network
mpc.version = '2';
mpc.baseMVA = 120;
mpc.bus = [
    1 3  0 0 0 0 1 1 0 230 1 1.1 0.9;
    2 1 30 5 0 0 1 1 0 230 1 1.1 0.9;
];
mpc.gen = [1 30 5 120 -120 1 60 1 150 0];
mpc.branch = [1 2 0 0.1 0 0 0 0 0 0 1 -360 360];
