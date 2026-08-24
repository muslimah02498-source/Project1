%% run_thetaStar.m
% Driver: runs thetaStar on the shared demo workspace and plots the result.
% All six planners use the same workspace via runPlannerDemo, so their
% path lengths and node counts are directly comparable.

clear; clc; close all;
addProjectPaths();

[path, info] = runPlannerDemo('thetaStar');

disp(path);
