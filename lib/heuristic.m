function h = heuristic(position, goal, metric)
%HEURISTIC Admissible distance estimate between two grid cells.
%
%   h = heuristic(position, goal)
%   h = heuristic(position, goal, metric)
%
%   METRIC is 'octile' (default), 'euclidean' or 'manhattan'.
%
%   Choose the metric to match the mover's cost model, or the search is
%   not optimal:
%       8-connected, diagonals cost sqrt(2)  -> 'octile'
%       8-connected, diagonals cost 1        -> 'chebyshev' (use 'octile'
%                                               with unit diagonals)
%       4-connected                          -> 'manhattan'
%
%   The original A* charged 1 for a diagonal step but estimated with
%   Euclidean distance, which over-estimates true cost and made the
%   search inadmissible (and so non-optimal).
%
%   Replaces four copies of this function that used two different
%   implementations, one of which pulled in the Statistics Toolbox via
%   pdist purely to measure the distance between two points.

    if nargin < 3 || isempty(metric)
        metric = 'octile';
    end

    d = abs(position - goal);

    switch lower(metric)
        case 'octile'
            % Cost of a diagonal step is sqrt(2), a straight step 1.
            dmin = min(d(1), d(2));
            dmax = max(d(1), d(2));
            h = (sqrt(2) - 1) * dmin + dmax;
        case 'chebyshev'
            h = max(d(1), d(2));
        case 'manhattan'
            h = d(1) + d(2);
        case 'euclidean'
            h = sqrt(d(1)^2 + d(2)^2);
        otherwise
            error('heuristic:badMetric', 'Unknown metric "%s".', metric);
    end
end
