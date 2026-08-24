function [path, info] = greedyBestFirstSearch(start_pos, end_pos, obstacles, grid, gridStep, origin)
%GREEDYBESTFIRSTSEARCH Greedy best-first search over an occupancy grid.
%
%   path = greedyBestFirstSearch(start_pos, end_pos, obstacles, grid, gridStep)
%   [path, info] = greedyBestFirstSearch(..., origin)
%
%   Expands purely by the heuristic, ignoring cost so far. Fast, and not
%   optimal by design -- that is the point of the algorithm, and the one
%   search here whose sub-optimality is intentional rather than a bug.
%
%   Now 8-connected with an octile heuristic. The original paired
%   4-connected moves with a Euclidean heuristic computed via pdist,
%   pulling in the Statistics Toolbox to measure the distance between two
%   points.
%
%   See also GRIDSEARCH.

    if nargin < 6, origin = [0 0]; end

    opts = struct('useG', false, 'useH', true, 'metric', 'octile', ...
                  'connectivity', 8, 'weighted', false, 'origin', origin);

    [path, info] = gridSearch(start_pos, end_pos, obstacles, grid, gridStep, opts);
end
