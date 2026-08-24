function [path, info] = runPlannerDemo(plannerName, showPlot)
%RUNPLANNERDEMO Run one grid planner on the shared demo workspace and plot it.
%
%   [path, info] = runPlannerDemo(plannerName)
%   [path, info] = runPlannerDemo(plannerName, showPlot)
%
%   PLANNERNAME is 'aStar', 'dijkstra', 'breadthFirstSearch',
%   'greedyBestFirstSearch', 'thetaStar' or 'jumpPointSearch'.
%
%   Every run_*.m driver calls this, so all six planners are compared on
%   the SAME workspace, obstacles and grid sizing. Previously the drivers
%   came in two divergent families: run_astar/run_greedyBestFirstSearch
%   used a 200x200 world with one obstacle set, +1 grid sizing and goal
%   [180 180], while run_bfs/run_dijkstra/run_jps/run_thetaStar used a
%   different obstacle set, no +1, and goal [150 150]. Any comparison of
%   path length or node count across the two families was meaningless.
%
%   The drivers also all crashed. Each assigned a variable named `grid`
%   and then called `grid on`; with `grid` live in the workspace MATLAB
%   cannot use command syntax, so the call was a parse error and no
%   driver ever reached its plot. The occupancy grid is named `occGrid`
%   here for that reason.

    addProjectPaths();

    if nargin < 2 || isempty(showPlot)
        showPlot = true;
    end

    %% Workspace ---------------------------------------------------------
    worldWidth  = 200;
    worldHeight = 200;
    gridStep    = 5;

    start_pos = [10, 10];
    end_pos   = [180, 180];

    obstacles = [ 60,  60;
                  60,  80;
                  60, 100;
                 100,  40;
                 120,  40;
                 140,  40;
                 100, 150;
                 120, 150];

    % Grid indices are 1-based with cell (1,1) on the origin, so a world
    % extent of W needs floor(W/step)+1 cells. Rows index X and columns
    % index Y -- the original drivers derived rows from HEIGHT, which was
    % masked only because every test workspace happened to be square.
    numRows = floor(worldWidth  / gridStep) + 1;
    numCols = floor(worldHeight / gridStep) + 1;
    occGrid = ones(numRows, numCols);

    %% Plan --------------------------------------------------------------
    planner = str2func(plannerName);
    t0 = tic;
    [path, info] = planner(start_pos, end_pos, obstacles, occGrid, gridStep);
    info.elapsed = toc(t0);

    if info.found
        fprintf('%-24s %3d waypoints, cost %7.2f, %4d expanded, %.4f s\n', ...
                plannerName, size(path, 1), info.cost, info.expanded, info.elapsed);
    else
        fprintf('%-24s no path (%s)\n', plannerName, info.reason);
    end

    %% Plot --------------------------------------------------------------
    if ~showPlot
        return;
    end

    figure('Name', plannerName); hold on; axis equal;
    title(sprintf('%s', plannerName), 'Interpreter', 'none');
    xlabel('X'); ylabel('Y');

    % Build the legend from real handles, so entries always match what was
    % actually drawn. The old drivers passed a fixed list of names to
    % legend() and silently mislabelled everything whenever the path was
    % empty or a non-line object was present.
    handles = [];
    labels  = {};

    h = scatter(obstacles(:,1), obstacles(:,2), 60, 'k', 'filled');
    handles(end+1) = h; labels{end+1} = 'Obstacles';

    if ~isempty(path)
        h = plot(path(:,1), path(:,2), 'b-o', 'LineWidth', 2, 'MarkerSize', 4);
        handles(end+1) = h; labels{end+1} = 'Path';
    else
        warning('runPlannerDemo:noPath', ...
                'No path returned by %s (%s) - nothing to plot.', ...
                plannerName, info.reason);
    end

    h = plot(start_pos(1), start_pos(2), 'gs', 'MarkerSize', 12, 'MarkerFaceColor', 'g');
    handles(end+1) = h; labels{end+1} = 'Start';

    h = plot(end_pos(1), end_pos(2), 'rs', 'MarkerSize', 12, 'MarkerFaceColor', 'r');
    handles(end+1) = h; labels{end+1} = 'Goal';

    legend(handles, labels, 'Location', 'northwest');
    xlim([-10, worldWidth + 10]);
    ylim([-10, worldHeight + 10]);
    grid on;
    hold off;
end
