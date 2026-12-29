function mpc = matpower_bus_identifier_parsing
% Intentional malformed identifiers and legacy numeric fields for the import regression.
mpc.version = '2';
mpc.baseMVA = 100MW;
mpc.bus = [
    0    3 0      0       0 0 1 1 0 230 1 1.1 0.9;
    2x   1 99     5       0 0 1 1 0 230 1 1.1 0.9;
    -2   1 99     5       0 0 1 1 0 230 1 1.1 0.9;
    1e40 1 99     5       0 0 1 1 0 230 1 1.1 0.9;
    1e9  1 12.5MW DEFAULT 0 0 1 1 0 230 1 1.1 0.9;
];
mpc.gen = [
    DEFAULT 99 0 50 -50 1 0 1 100 0;
    0.5     99 0 50 -50 1 0 1 100 0;
    42      99 0 50 -50 1 0 1 100 0;
    0       12 0 50 -50 1 0 1 100 0;
];
mpc.branch = [
    0    42         0       0.1   0 0 0 0 0 0 1 0 0;
    0    1e9suffix  0       0.1   0 0 0 0 0 0 1 0 0;
    0    1e9        DEFAULT 0.1pu 0 0 0 0 0 0 1 0 0;
];
