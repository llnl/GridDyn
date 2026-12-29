function [event,buschange,linechange] = matdyn_event_identifier_parsing
event = [0.2 1];
buschange = [
    0.2  2x     3  999;
    0.2  2.5    3  999;
    0.2  99     3  999;
    0.2  2      3;
    0.2s 2e0    3  12.5MW;
    0.3s 2      3  DEFAULT;
];
linechange = [
    0.2  1.5     4  999;
    0.2  1e40    4  999;
    0.2  99      4  999;
    0.2s 1       4  0.2pu;
];
