% Deliberate invalid identifiers and legacy numeric fields for reader coverage.
Bus.con = [
    1    230;
    2x   230;
    -2   230;
    1e40 230;
    1e9  230;
];
SW.con = [1 100 230 1.0 0];
PQ.con = [
    2          100 230 0.9 5;
    1e9suffix  100 230 0.9 5;
    1e9;
    1e9        100 230 0.25pu DEFAULT;
];
Line.con = [
    1 2    100 230 60 0 0 0.01    0.10  0;
    1 1.9  100 230 60 0 0 0.01    0.10  0;
    1 1e9  100 230 60 0 0 DEFAULT 0.1pu 0;
];
Breaker.con = [
    1    0 100 230 60 1 0.2 0.3;
    3.5  0 100 230 60 1 0.2 0.3;
    3    0 100 230 60 1 0.2 0.3;
];
