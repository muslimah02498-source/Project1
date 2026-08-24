%% run_lineCrossCircle.m
% Driver: exercises lineCrossCircle on several configurations.
%
% The original driver tested exactly one case: the segment (0,0)-(100,100)
% against a circle at (50,50). That case is symmetric about the line y=x,
% which is precisely the situation in which the old origin-centred formula
% coincidentally agreed with the correct answer. The asymmetric and
% horizontal cases below are the ones it got wrong.

clear; clc; close all;
addProjectPaths();

cases = {
    % name                       lineStart    lineEnd      centre     radius  expected
    'symmetric hit',             [0 0],       [100 100],   [50 50],   15,     true
    'off-origin hit',            [0 100],     [200 100],   [120 90],  25,     true
    'off-origin miss',           [0 100],     [200 100],   [120 40],  25,     false
    'horizontal tangent-ish',    [0 50],      [100 50],    [50 65],   15,     true
    'horizontal clear miss',     [0 50],      [100 50],    [50 90],   15,     false
    'endpoint inside',           [50 50],     [200 200],   [50 50],   10,     true
    'segment stops short',       [0 0],       [20 20],     [100 100], 15,     false
};

fprintf('%-26s %-8s %-8s %s\n', 'case', 'got', 'expect', 'result');
allOk = true;

for k = 1:size(cases, 1)
    got = lineCrossCircle(cases{k,2}, cases{k,3}, cases{k,4}, cases{k,5});
    expected = cases{k,6};
    ok = (got == expected);
    allOk = allOk && ok;

    if ok, verdict = 'ok'; else, verdict = 'MISMATCH'; end
    fprintf('%-26s %-8d %-8d %s\n', cases{k,1}, got, expected, verdict);
end

if allOk
    fprintf('\nAll %d cases behave as expected.\n', size(cases, 1));
else
    fprintf('\nSome cases did not match.\n');
end

%% Visualise the off-origin pair, which is what the old code got wrong
figure; hold on; axis equal;
theta = linspace(0, 2*pi, 200);

hLine = plot([0 200], [100 100], 'b-', 'LineWidth', 2);
hHit  = plot(120 + 25*cos(theta), 90 + 25*sin(theta), 'r-', 'LineWidth', 1.5);
hMiss = plot(120 + 25*cos(theta), 40 + 25*sin(theta), 'k--', 'LineWidth', 1.5);

legend([hLine, hHit, hMiss], {'Segment', 'Circle (crosses)', 'Circle (misses)'}, ...
       'Location', 'northwest');
title('lineCrossCircle: off-origin circles');
grid on;
hold off;
