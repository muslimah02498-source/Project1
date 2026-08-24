%% run_astar.m
% Driver script: sets up a workspace, obstacles, and grid, then calls
% aStar() and plots the resulting path.
%
% Requires on the MATLAB path:
%   aStar.m               (uploaded)
%   findClosestObstacle.m (not included - must return [x y] of the
%                           obstacle in `obstacles` closest to a query point)
%   PriorityQueue.m        (not included - class with insert(item,priority),
%                           pop(), isEmpty())

clear; clc; close all;

%% 1. Define the workspace
% Real-world units (e.g. cm or m - whatever your obstacles/positions use)
worldWidth  = 200;   % extent in X
worldHeight = 200;   % extent in Y
gridStep    = 5;     % size of one grid cell, in the same units

%% 2. Start and goal positions (in real-world coordinates, NOT grid indices)
start_pos = [10, 10];
end_pos   = [180, 180];

%% 3. Obstacles (Nx2 list of real-world [x, y] points)
% Replace this with your actual obstacle coordinates, e.g. loaded from
% a sensor scan, a map file, or hard-coded like below.
obstacles = [
    60,  60;
    60,  80;
    60, 100;
    100, 40;
    120, 40;
    140, 40;
    100, 150;
    120, 150
];

%% 4. Initialize the grid
% aStar.m overwrites every cell based on distance to the nearest
% obstacle, so the initial values here don't matter much - just size it
% correctly based on the workspace extent and gridStep.
gridRows = ceil(worldWidth  / gridStep) + 1;
gridCols = ceil(worldHeight / gridStep) + 1;
grid = ones(gridRows, gridCols);

%% 5. Run A*
path = aStar(start_pos, end_pos, obstacles, grid, gridStep);

%% 6. Plot the result
figure; hold on; axis equal;
title('A* Path Planning');
xlabel('X'); ylabel('Y');

% Obstacles
scatter(obstacles(:,1), obstacles(:,2), 60, 'k', 'filled', ...
    'DisplayName', 'Obstacles');

% Path
if ~isempty(path)
    plot(path(:,1), path(:,2), 'b-o', 'LineWidth', 2, ...
        'DisplayName', 'Path');
else
    warning('No path was returned - nothing to plot.');
end

% Start / goal
plot(start_pos(1), start_pos(2), 'gs', 'MarkerSize', 12, ...
    'MarkerFaceColor', 'g', 'DisplayName', 'Start');
plot(end_pos(1), end_pos(2), 'rs', 'MarkerSize', 12, ...
    'MarkerFaceColor', 'r', 'DisplayName', 'Goal');

legend('Location', 'bestoutside');
grid on;
hold off;