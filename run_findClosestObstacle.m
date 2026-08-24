%% run_findClosestObstacle.m
% Driver: exercises findClosestObstacle, including the empty-list case
% that used to throw by indexing row 0.

clear; clc;
addProjectPaths();

swarm_obs = [ 50,  50;
              80,  60;
             100, 100;
             120,  40];

targets = [70 55; 10 10; 118 42];

for k = 1:size(targets, 1)
    [coords, dist] = findClosestObstacle(targets(k, :), swarm_obs);
    fprintf('target [%3d %3d] -> closest [%3d %3d] at distance %.3f\n', ...
            targets(k,1), targets(k,2), coords(1), coords(2), dist);
end

% Empty obstacle list: returns [] and Inf rather than erroring, so callers
% can simply test the distance instead of guarding the call.
[coords, dist] = findClosestObstacle([70 55], []);
fprintf('\nempty list        -> coords is %dx%d, distance %g\n', ...
        size(coords, 1), size(coords, 2), dist);
