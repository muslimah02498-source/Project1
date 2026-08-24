function [path, info] = jumpPointSearch(start_pos, end_pos, obstacles, grid, gridStep, origin)
%JUMPPOINTSEARCH Jump Point Search over a uniform-cost 8-connected grid.
%
%   path = jumpPointSearch(start_pos, end_pos, obstacles, grid, gridStep)
%   [path, info] = jumpPointSearch(..., origin)
%
%   JPS is A* with symmetry breaking: instead of expanding every
%   neighbour, it "jumps" along a direction until it finds a cell that has
%   a forced neighbour (one only reachable by passing through the jump
%   point), the goal, or an obstacle. Identical-cost paths that differ
%   only in the order of their steps are collapsed into one, so far fewer
%   nodes are expanded than plain A* for the same optimal result.
%
%   The previous file called itself JPS but contained no pruning at all:
%   a FIFO queue with no open list, an unused heuristic, and getNeighbours
%   enqueueing every clear neighbour with jump points added on top. It was
%   8-connected BFS doing strictly more work than BFS. Both of its
%   forced-neighbour predicates were also broken -- the straight case
%   reduced to isClear(n) && isClear(n), vacuously true for every clear
%   cell, and the diagonal case tested for a CLEAR cell where the
%   definition requires a BLOCKED one. The mandatory diagonal recursion
%   was missing entirely, which made the search incomplete: it could jump
%   past the only route to the goal and report no path.
%
%   Uniform cost is assumed (straight 1, diagonal sqrt(2)); JPS is not
%   valid on a weighted grid, so cell costs are treated as blocked/free.
%
%   See also ASTAR, GRIDSEARCH.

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
    grid = inflateObstacles(gridSize, obstacles, gridStep, struct('origin', origin));

    % Boolean walkability, so every helper asks the same question.
    walkable = (grid == 1);

    [sr, sc] = worldToGrid(start_pos, gridStep, gridSize, origin);
    [gr, gc] = worldToGrid(end_pos,   gridStep, gridSize, origin);
    start = [sr, sc];
    goal  = [gr, gc];

    if ~walkable(sr, sc), info.reason = 'start blocked'; path = []; return; end
    if ~walkable(gr, gc), info.reason = 'goal blocked';  path = []; return; end

    closed = false(gridSize);
    gScore = inf(gridSize);
    parent = zeros(gridSize);

    gScore(sr, sc) = 0;

    queue = PriorityQueue();
    queue.insert(start, heuristic(start, goal, 'octile'));

    foundGoal = false;

    while ~queue.isEmpty()
        current = queue.pop();
        r = current(1);
        c = current(2);

        if closed(r, c)
            continue;
        end
        closed(r, c) = true;
        info.expanded = info.expanded + 1;

        if r == goal(1) && c == goal(2)
            foundGoal = true;
            break;
        end

        dirs = successorDirections(current, parent, walkable, gridSize);

        for k = 1:size(dirs, 1)
            jp = jump(current, dirs(k, :), goal, walkable, gridSize);
            if isempty(jp)
                continue;
            end
            if closed(jp(1), jp(2))
                continue;
            end

            tentative = gScore(r, c) + heuristic(current, jp, 'octile');

            if tentative < gScore(jp(1), jp(2))
                gScore(jp(1), jp(2)) = tentative;
                % Both parent and cost are recorded before queueing. The
                % original enqueued jump points without setting either,
                % which left a zero in the parent map and crashed path
                % reconstruction with an index of 0.
                parent(jp(1), jp(2)) = sub2ind(gridSize, r, c);
                queue.insert(jp, tentative + heuristic(jp, goal, 'octile'));
            end
        end
    end

    if ~foundGoal
        info.reason = 'no route'; path = []; return;
    end

    % Parent links connect jump points, which are not adjacent, so expand
    % each segment back into single steps for a usable waypoint list.
    cells   = goal;
    current = goal;
    guard   = 0;
    maxSteps = gridSize(1) * gridSize(2) + 1;

    while ~isequal(current, start)
        idx = parent(current(1), current(2));
        if idx == 0
            info.reason = 'broken parent chain'; path = []; return;
        end
        prev = [mod(idx - 1, gridSize(1)) + 1, floor((idx - 1) / gridSize(1)) + 1];

        seg = interpolateSegment(prev, current);
        cells = [seg(1:end-1, :); cells];  %#ok<AGROW>

        current = prev;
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

% ------------------------------------------------------------------------

function jp = jump(from, d, goal, walkable, gridSize)
%JUMP Advance from FROM in direction D until a jump point is found.
%   Returns [] when the scan runs into an obstacle or the grid edge.

    jp = [];
    n  = from + d;

    while true
        if ~isFree(n, walkable, gridSize)
            return;                     % blocked or off-grid: no jump point
        end
        if isequal(n, goal)
            jp = n;                     % the goal is always a jump point
            return;
        end
        if hasForcedNeighbour(n, d, walkable, gridSize)
            jp = n;
            return;
        end

        if d(1) ~= 0 && d(2) ~= 0
            % Diagonal move: before continuing diagonally, scan both
            % straight components. If either finds a jump point, this cell
            % is itself a jump point. Omitting this recursion is what made
            % the previous implementation incomplete -- a diagonal scan
            % could sail past the only opening to the goal.
            if ~isempty(jump(n, [d(1) 0], goal, walkable, gridSize)) || ...
               ~isempty(jump(n, [0 d(2)], goal, walkable, gridSize))
                jp = n;
                return;
            end
        end

        n = n + d;
    end
end

function tf = hasForcedNeighbour(n, d, walkable, gridSize)
%HASFORCEDNEIGHBOUR True if N has a neighbour only reachable through N.
%   A forced neighbour requires an adjacent cell to be BLOCKED and the
%   cell diagonally beyond it to be FREE.

    tf = false;

    if d(1) ~= 0 && d(2) ~= 0
        % Diagonal travel.
        if ~isFree(n + [-d(1), 0], walkable, gridSize) && ...
            isFree(n + [-d(1), d(2)], walkable, gridSize)
            tf = true; return;
        end
        if ~isFree(n + [0, -d(2)], walkable, gridSize) && ...
            isFree(n + [d(1), -d(2)], walkable, gridSize)
            tf = true; return;
        end
    elseif d(1) ~= 0
        % Travelling along rows: check the two perpendicular sides.
        if ~isFree(n + [0, 1], walkable, gridSize) && ...
            isFree(n + [d(1), 1], walkable, gridSize)
            tf = true; return;
        end
        if ~isFree(n + [0, -1], walkable, gridSize) && ...
            isFree(n + [d(1), -1], walkable, gridSize)
            tf = true; return;
        end
    else
        % Travelling along columns.
        if ~isFree(n + [1, 0], walkable, gridSize) && ...
            isFree(n + [1, d(2)], walkable, gridSize)
            tf = true; return;
        end
        if ~isFree(n + [-1, 0], walkable, gridSize) && ...
            isFree(n + [-1, d(2)], walkable, gridSize)
            tf = true; return;
        end
    end
end

function dirs = successorDirections(cell, parent, walkable, gridSize)
%SUCCESSORDIRECTIONS Pruned set of directions to scan from CELL.
%   The start node (no parent) scans all eight. Every other node scans
%   only the directions not dominated by its arrival direction.

    idx = parent(cell(1), cell(2));

    if idx == 0
        dirs = [0 -1; 0 1; -1 0; 1 0; -1 -1; -1 1; 1 -1; 1 1];
        return;
    end

    par = [mod(idx - 1, gridSize(1)) + 1, floor((idx - 1) / gridSize(1)) + 1];

    d = sign(cell - par);   % unit arrival direction
    dirs = zeros(0, 2);

    if d(1) ~= 0 && d(2) ~= 0
        % Natural successors of a diagonal move.
        if isFree(cell + [d(1) 0], walkable, gridSize)
            dirs = [dirs; d(1) 0];
        end
        if isFree(cell + [0 d(2)], walkable, gridSize)
            dirs = [dirs; 0 d(2)];
        end
        if isFree(cell + [d(1) 0], walkable, gridSize) || ...
           isFree(cell + [0 d(2)], walkable, gridSize)
            dirs = [dirs; d];
        end
        % Forced successors.
        if ~isFree(cell + [-d(1) 0], walkable, gridSize)
            dirs = [dirs; -d(1) d(2)];
        end
        if ~isFree(cell + [0 -d(2)], walkable, gridSize)
            dirs = [dirs; d(1) -d(2)];
        end
    elseif d(1) ~= 0
        if isFree(cell + [d(1) 0], walkable, gridSize)
            dirs = [dirs; d(1) 0];
        end
        if ~isFree(cell + [0 1], walkable, gridSize)
            dirs = [dirs; d(1) 1];
        end
        if ~isFree(cell + [0 -1], walkable, gridSize)
            dirs = [dirs; d(1) -1];
        end
    else
        if isFree(cell + [0 d(2)], walkable, gridSize)
            dirs = [dirs; 0 d(2)];
        end
        if ~isFree(cell + [1 0], walkable, gridSize)
            dirs = [dirs; 1 d(2)];
        end
        if ~isFree(cell + [-1 0], walkable, gridSize)
            dirs = [dirs; -1 d(2)];
        end
    end
end

function tf = isFree(cell, walkable, gridSize)
    if cell(1) < 1 || cell(1) > gridSize(1) || ...
       cell(2) < 1 || cell(2) > gridSize(2)
        tf = false;
        return;
    end
    tf = walkable(cell(1), cell(2));
end

function seg = interpolateSegment(a, b)
%INTERPOLATESEGMENT Single-step cells from A to B along a straight or
%   diagonal line, inclusive of both ends.
    d = sign(b - a);
    n = max(abs(b - a));
    if n == 0
        seg = a;
        return;
    end
    seg = repmat(a, n + 1, 1) + (0:n)' * d;
end
