function [path, info] = aStar(start_pos, end_pos, obstacles, grid, gridStep, origin)
%ASTAR A* search over an occupancy grid.
%
%   path = aStar(start_pos, end_pos, obstacles, grid, gridStep)
%   [path, info] = aStar(..., origin)
%
%   Returns an M-by-2 list of world coordinates, or [] if no route exists.
%   INFO.reason distinguishes 'start blocked', 'goal blocked' and
%   'no route'.
%
%   The heuristic is octile, matching the sqrt(2) cost of a diagonal step.
%   The original charged 1 for a diagonal but estimated with Euclidean
%   distance, which over-estimates true cost -- an inadmissible heuristic,
%   so the paths it returned were not optimal. Combined with marking cells
%   visited when they were queued rather than when they were expanded,
%   the search could never revise a cost downward either.
%
%   See also GRIDSEARCH, DIJKSTRA, THETASTAR.

    if nargin < 6, origin = [0 0]; end

    opts = struct('useG', true, 'useH', true, 'metric', 'octile', ...
                  'connectivity', 8, 'weighted', false, 'origin', origin);

    [path, info] = gridSearch(start_pos, end_pos, obstacles, grid, gridStep, opts);
end
