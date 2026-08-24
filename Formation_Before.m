%% Formation_Before.m
% Baseline: formation control only, no obstacles and no goal-seeking.
%
% Now a thin wrapper over formationSim. This file previously ended with
% axis([x_min x_max y_min y_max]) where those four variables were defined
% only inside a commented-out block, so it ALWAYS threw on its final line
% -- the one script in the set that could not run to completion.

clear; clc; close all;
addProjectPaths();

results = formationSim(struct( ...
    'obstacles',  'none', ...
    'controller', 'formation', ...
    'guidance',   'direct', ...
    'showPlots',  true, ...
    'verbose',    true));
