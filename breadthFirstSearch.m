function [path, info] = breadthFirstSearch(start_pos, end_pos, obstacles, grid, gridStep, origin)
%BREADTHFIRSTSEARCH Breadth-first search over an occupancy grid.
%
%   path = breadthFirstSearch(start_pos, end_pos, obstacles, grid, gridStep)
%   [path, info] = breadthFirstSearch(..., origin)
%
%   Uniform step cost and no heuristic, expanded in cost order.
%
%   Now 8-connected, matching the other planners. It was the only
%   4-connected search in the set, which meant the benchmark table was
%   comparing paths across two different graphs -- BFS was structurally
%   unable to produce the diagonal routes the others could, so its longer
%   paths reflected the connectivity, not the algorithm.
%
%   For a genuinely 4-connected comparison, call gridSearch directly with
%   opts.connectivity = 4 and opts.metric = 'manhattan'.
%
%   See also GRIDSEARCH.

    if nargin < 6, origin = [0 0]; end

    opts = struct('useG', true, 'useH', false, 'metric', 'octile', ...
                  'connectivity', 8, 'weighted', false, 'origin', origin);

    [path, info] = gridSearch(start_pos, end_pos, obstacles, grid, gridStep, opts);
end
