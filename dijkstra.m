function [path, info] = dijkstra(start_pos, end_pos, obstacles, grid, gridStep, origin)
%DIJKSTRA Uniform-cost search over a weighted occupancy grid.
%
%   path = dijkstra(start_pos, end_pos, obstacles, grid, gridStep)
%   [path, info] = dijkstra(..., origin)
%
%   Expands by cost-so-far with no heuristic, and uses the grid's cell
%   costs as edge weights so that cells near an obstacle are genuinely
%   more expensive to traverse than open ground.
%
%   The original computed those costs (5 near an obstacle, 10 very near,
%   1 elsewhere) and then never used them: every edge cost 1, so it was
%   Dijkstra in name only. With a uniform cost and cells marked visited at
%   insertion time, it degenerated to breadth-first search.
%
%   See also GRIDSEARCH, ASTAR.

    if nargin < 6, origin = [0 0]; end

    opts = struct('useG', true, 'useH', false, 'metric', 'octile', ...
                  'connectivity', 8, 'weighted', true, 'origin', origin);

    [path, info] = gridSearch(start_pos, end_pos, obstacles, grid, gridStep, opts);
end
