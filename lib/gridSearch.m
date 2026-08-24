function [path, info] = gridSearch(start_pos, end_pos, obstacles, grid, gridStep, opts)
%GRIDSEARCH Best-first search over an occupancy grid.
%
%   [path, info] = gridSearch(start_pos, end_pos, obstacles, grid, gridStep, opts)
%
%   One implementation behind aStar, dijkstra, breadthFirstSearch and
%   greedyBestFirstSearch, which were four near-identical copies carrying
%   the same bugs in parallel.
%
%   OPTS fields:
%       .useG        include cost-so-far in the priority   (default true)
%       .useH        include the heuristic in the priority (default true)
%       .metric      heuristic metric                      (default 'octile')
%       .connectivity 4 or 8                               (default 8)
%       .weighted    use grid cell costs as edge weights   (default false)
%       .origin      world coords of cell (1,1)            (default [0 0])
%       .inflate     options passed to inflateObstacles    (default struct())
%
%   The four classic searches fall out of the two flags:
%       A*      useG=true,  useH=true
%       Dijkstra useG=true, useH=false, weighted=true
%       BFS     useG=true,  useH=false   (uniform cost)
%       Greedy  useG=false, useH=true
%
%   PATH is an M-by-2 list of world coordinates from start to goal, or []
%   if none exists. INFO reports .found, .reason, .expanded and .cost.
%
%   Fixes applied here that were wrong in every original copy:
%     * visited is set at POP time, not insert time, so a cell's cost can
%       still be improved by a cheaper route discovered later. Marking at
%       insert time is what made A* and Dijkstra return non-optimal paths.
%     * stale heap entries are skipped using the popped priority.
%     * the grid<->world transforms are exact inverses (lib/worldToGrid).
%     * the returned path is not downsampled. The originals dropped every
%       second waypoint with no line-of-sight check, so the emitted
%       polyline could cut through the obstacles the search had avoided.
%     * a blocked start or goal is reported distinctly from "no route".

    if nargin < 6, opts = struct(); end
    if ~isfield(opts, 'useG'),         opts.useG = true;          end
    if ~isfield(opts, 'useH'),         opts.useH = true;          end
    if ~isfield(opts, 'metric'),       opts.metric = 'octile';    end
    if ~isfield(opts, 'connectivity'), opts.connectivity = 8;     end
    if ~isfield(opts, 'weighted'),     opts.weighted = false;     end
    if ~isfield(opts, 'origin'),       opts.origin = [0 0];       end
    if ~isfield(opts, 'inflate'),      opts.inflate = struct();   end

    opts.inflate.origin = opts.origin;

    info = struct('found', false, 'reason', '', 'expanded', 0, 'cost', Inf);

    % ---- Grid sizing -----------------------------------------------------
    % The caller may pass an empty grid (the simulation does, before any
    % obstacle has been seen). Deriving a size from the problem extent is
    % better than searching a 0-by-0 map and reporting "no path" forever.
    if isempty(grid)
        [grid, opts.origin] = autoGrid(start_pos, end_pos, obstacles, gridStep);
        opts.inflate.origin = opts.origin;
    end
    gridSize = size(grid);

    % Cell costs: 1 = free, >1 = blocked or expensive.
    grid = inflateObstacles(gridSize, obstacles, gridStep, opts.inflate);

    % ---- Endpoints -------------------------------------------------------
    [sr, sc] = worldToGrid(start_pos, gridStep, gridSize, opts.origin);
    [gr, gc] = worldToGrid(end_pos,   gridStep, gridSize, opts.origin);
    start = [sr, sc];
    goal  = [gr, gc];

    if grid(sr, sc) > 1
        info.reason = 'start blocked';
        path = [];
        return;
    end
    if grid(gr, gc) > 1
        % Distinguishing this from a genuinely disconnected map matters:
        % the original exhausted the whole queue and reported "No path
        % found" with no way to tell the two apart.
        info.reason = 'goal blocked';
        path = [];
        return;
    end

    % ---- Search ----------------------------------------------------------
    if opts.connectivity == 4
        moves = [0 -1; 0 1; -1 0; 1 0];
    else
        moves = [0 -1; 0 1; -1 0; 1 0; -1 -1; -1 1; 1 -1; 1 1];
    end
    stepCost = sqrt(sum(moves.^2, 2));   % 1 for straight, sqrt(2) diagonal

    visited = false(gridSize);
    gScore  = inf(gridSize);
    parent  = zeros(gridSize);

    gScore(sr, sc) = 0;

    queue = PriorityQueue();
    queue.insert(start, priorityOf(0, start, goal, opts));

    foundGoal = false;

    while ~queue.isEmpty()
        [current, pri] = queue.pop();
        r = current(1);
        c = current(2);

        % Lazy deletion: skip entries superseded by a cheaper route.
        if visited(r, c)
            continue;
        end
        if opts.useG && opts.useH && pri > priorityOf(gScore(r, c), current, goal, opts) + 1e-9
            continue;
        end

        visited(r, c) = true;
        info.expanded = info.expanded + 1;

        if r == goal(1) && c == goal(2)
            foundGoal = true;
            break;
        end

        for i = 1:size(moves, 1)
            nr = r + moves(i, 1);
            nc = c + moves(i, 2);

            if nr < 1 || nr > gridSize(1) || nc < 1 || nc > gridSize(2)
                continue;
            end
            if grid(nr, nc) > 1 || visited(nr, nc)
                continue;
            end

            if opts.weighted
                step = stepCost(i) * grid(nr, nc);
            else
                step = stepCost(i);
            end

            tentative = gScore(r, c) + step;

            if tentative < gScore(nr, nc)
                gScore(nr, nc) = tentative;
                parent(nr, nc) = sub2ind(gridSize, r, c);
                queue.insert([nr nc], ...
                             priorityOf(tentative, [nr nc], goal, opts));
            end
        end
    end

    % ---- Result ----------------------------------------------------------
    if ~foundGoal
        info.reason = 'no route';
        path = [];
        return;
    end

    cells = reconstructPath(parent, start, goal, gridSize);
    if isempty(cells)
        info.reason = 'broken parent chain';
        path = [];
        return;
    end

    info.found  = true;
    info.reason = 'ok';
    info.cost   = gScore(goal(1), goal(2));

    path = gridToWorld(cells(:, 1), cells(:, 2), gridStep, opts.origin);

    % Land exactly on the requested goal rather than on its cell centre.
    if norm(path(end, :) - end_pos(:)') > 1e-9
        path = [path; end_pos(1), end_pos(2)];
    end
end

function p = priorityOf(g, cell, goal, opts)
    p = 0;
    if opts.useG
        p = p + g;
    end
    if opts.useH
        p = p + heuristic(cell, goal, opts.metric);
    end
end

function [grid, origin] = autoGrid(start_pos, end_pos, obstacles, gridStep)
    pts = [start_pos(:)'; end_pos(:)'];
    if ~isempty(obstacles)
        pts = [pts; obstacles];
    end

    pad    = 10 * gridStep;
    minXY  = min(pts, [], 1) - pad;
    maxXY  = max(pts, [], 1) + pad;
    origin = minXY;

    nRows = max(2, ceil((maxXY(1) - minXY(1)) / gridStep) + 1);
    nCols = max(2, ceil((maxXY(2) - minXY(2)) / gridStep) + 1);
    grid  = ones(nRows, nCols);
end
