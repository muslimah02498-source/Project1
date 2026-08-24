function [path, info] = thetaStar(start_pos, end_pos, obstacles, grid, gridStep, origin)
%THETASTAR Any-angle path planning (Theta*).
%
%   path = thetaStar(start_pos, end_pos, obstacles, grid, gridStep)
%   [path, info] = thetaStar(..., origin)
%
%   Theta* is A* with one extra step: when relaxing a neighbour, first
%   test line of sight from the CURRENT CELL'S PARENT to that neighbour.
%   If the parent can see it, the neighbour inherits the grandparent as
%   its parent and its cost becomes the straight-line distance from there.
%   That is what produces any-angle paths not constrained to the 8
%   compass directions.
%
%   The file previously named thetaStar.m contained none of that. It set
%   parent(next) = current unconditionally and called its line-of-sight
%   test between a cell and its immediate neighbour, where the answer is
%   always true and carries no information. It was A* with a no-op --
%   strictly slower, and producing identical grid-constrained output.
%
%   See also ASTAR, GRIDLINEOFSIGHT.

    if nargin < 6, origin = [0 0]; end

    info = struct('found', false, 'reason', '', 'expanded', 0, 'cost', Inf);

    if isempty(grid)
        pts = [start_pos(:)'; end_pos(:)'];
        if ~isempty(obstacles), pts = [pts; obstacles]; end
        pad    = 10 * gridStep;
        origin = min(pts, [], 1) - pad;
        maxXY  = max(pts, [], 1) + pad;
        grid   = ones(max(2, ceil((maxXY(1)-origin(1))/gridStep)+1), ...
                      max(2, ceil((maxXY(2)-origin(2))/gridStep)+1));
    end

    gridSize = size(grid);
    inflateOpts = struct('origin', origin);
    grid = inflateObstacles(gridSize, obstacles, gridStep, inflateOpts);

    [sr, sc] = worldToGrid(start_pos, gridStep, gridSize, origin);
    [gr, gc] = worldToGrid(end_pos,   gridStep, gridSize, origin);
    start = [sr, sc];
    goal  = [gr, gc];

    if grid(sr, sc) > 1
        info.reason = 'start blocked'; path = []; return;
    end
    if grid(gr, gc) > 1
        info.reason = 'goal blocked';  path = []; return;
    end

    moves = [0 -1; 0 1; -1 0; 1 0; -1 -1; -1 1; 1 -1; 1 1];

    visited = false(gridSize);
    gScore  = inf(gridSize);
    parent  = zeros(gridSize);

    gScore(sr, sc) = 0;
    parent(sr, sc) = sub2ind(gridSize, sr, sc);   % start is its own parent

    queue = PriorityQueue();
    queue.insert(start, heuristic(start, goal, 'euclidean'));

    foundGoal = false;

    while ~queue.isEmpty()
        current = queue.pop();
        r = current(1);
        c = current(2);

        if visited(r, c)
            continue;      % stale duplicate
        end
        visited(r, c) = true;
        info.expanded = info.expanded + 1;

        if r == goal(1) && c == goal(2)
            foundGoal = true;
            break;
        end

        % Grandparent of the current cell, in [row col].
        pIdx = parent(r, c);
        par  = [mod(pIdx - 1, gridSize(1)) + 1, floor((pIdx - 1) / gridSize(1)) + 1];

        for i = 1:size(moves, 1)
            nr = r + moves(i, 1);
            nc = c + moves(i, 2);

            if nr < 1 || nr > gridSize(1) || nc < 1 || nc > gridSize(2)
                continue;
            end
            if grid(nr, nc) > 1 || visited(nr, nc)
                continue;
            end

            % --- Path 2: can the parent see this neighbour directly? -----
            if gridLineOfSight(par, [nr nc], grid)
                cand       = gScore(par(1), par(2)) + ...
                             heuristic(par, [nr nc], 'euclidean');
                candParent = pIdx;
            else
                % --- Path 1: ordinary A* relaxation through current ------
                cand       = gScore(r, c) + ...
                             heuristic([r c], [nr nc], 'euclidean');
                candParent = sub2ind(gridSize, r, c);
            end

            if cand < gScore(nr, nc)
                gScore(nr, nc) = cand;
                parent(nr, nc) = candParent;
                queue.insert([nr nc], cand + heuristic([nr nc], goal, 'euclidean'));
            end
        end
    end

    if ~foundGoal
        info.reason = 'no route'; path = []; return;
    end

    % Walk the parent chain. Theta* parents are not adjacent cells, so
    % this cannot reuse reconstructPath's step-by-step decode.
    cells   = goal;
    current = goal;
    guard   = 0;
    maxSteps = gridSize(1) * gridSize(2) + 1;

    while ~isequal(current, start)
        idx = parent(current(1), current(2));
        if idx == 0
            info.reason = 'broken parent chain'; path = []; return;
        end
        current = [mod(idx - 1, gridSize(1)) + 1, floor((idx - 1) / gridSize(1)) + 1];
        cells = [current; cells];  %#ok<AGROW>

        guard = guard + 1;
        if guard > maxSteps
            info.reason = 'cycle in parent chain'; path = []; return;
        end
    end

    info.found  = true;
    info.reason = 'ok';
    info.cost   = gScore(goal(1), goal(2));

    path = gridToWorld(cells(:, 1), cells(:, 2), gridStep, origin);

    if norm(path(end, :) - end_pos(:)') > 1e-9
        path = [path; end_pos(1), end_pos(2)];
    end
end
