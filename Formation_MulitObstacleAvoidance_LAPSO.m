%% Formation_MulitObstacleAvoidance_LAPSO.m
% Look-ahead PSO with multiple circular jam zones.
%
% Look-ahead candidates are now feasibility-checked before they can become
% a personal or global best. The original stored hypothetical positions the
% swarm never occupied with no such check, so the global best could land
% inside an obstacle and drag every agent toward it.

clear; clc; close all;
addProjectPaths();

results = formationSim(struct( ...
    'obstacles',  'circles', ...
    'controller', 'lapso', ...
    'guidance',   'direct', ...
    'showPlots',  true, ...
    'verbose',    true));
