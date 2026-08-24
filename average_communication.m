dronePositions = [10, 20;   % drone 1: x=10, y=20
                   15, 25;   % drone 2: x=15, y=25
                   30, 40];  % drone 3: x=30, y=40

r0 = 5;      % example value - pick your own
beta = 0.5;  % example value
v = 2;       % example value
R = 100;     % communication range

avgCommQuality = calcAvgCommQuality(dronePositions, r0, beta, v, R);
disp(avgCommQuality);