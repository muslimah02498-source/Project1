%% run_lineCrossesSquare.m
% Driver: exercises lineCrossesSquare on several configurations, including
% the collinear-touching cases that the general-position test used to
% mishandle.

clear; clc; close all;
addProjectPaths();

cases = {
    % name                    lineStart   lineEnd      centre    side  expected
    'diagonal through',       [0 0],      [100 100],   [50 50],  20,   true
    'passes above',           [0 90],     [100 90],    [50 50],  20,   false
    'clips top edge',         [0 60],     [100 60],    [50 50],  20,   true
    'endpoint inside',        [50 50],    [200 200],   [50 50],  20,   true
    'collinear along edge',   [0 40],     [100 40],    [50 50],  20,   true
    'stops short',            [0 0],      [20 20],     [50 50],  20,   false
    'misses entirely',        [0 0],      [10 100],    [50 50],  20,   false
};

fprintf('%-24s %-8s %-8s %s\n', 'case', 'got', 'expect', 'result');
allOk = true;

for k = 1:size(cases, 1)
    got = lineCrossesSquare(cases{k,2}, cases{k,3}, cases{k,4}, cases{k,5});
    expected = cases{k,6};
    ok = (got == expected);
    allOk = allOk && ok;

    if ok, verdict = 'ok'; else, verdict = 'MISMATCH'; end
    fprintf('%-24s %-8d %-8d %s\n', cases{k,1}, got, expected, verdict);
end

if allOk
    fprintf('\nAll %d cases behave as expected.\n', size(cases, 1));
else
    fprintf('\nSome cases did not match.\n');
end

%% Visualise the first case
figure; hold on; axis equal;

squareCenter = [50, 50];
sideLength   = 20;
sx = squareCenter(1) - sideLength/2;
sy = squareCenter(2) - sideLength/2;

hLine = plot([0 100], [0 100], 'b-', 'LineWidth', 2);
% rectangle() produces no legendable object, so the square is drawn as a
% closed polyline instead. The old driver named it in the legend anyway,
% which silently attached that label to the wrong handle.
hSq = plot([sx sx+sideLength sx+sideLength sx sx], ...
           [sy sy sy+sideLength sy+sideLength sy], 'r-', 'LineWidth', 1.5);

legend([hLine, hSq], {'Segment', 'Square'}, 'Location', 'northwest');
title('lineCrossesSquare: diagonal through the square');
grid on;
hold off;
