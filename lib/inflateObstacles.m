function grid = inflateObstacles(gridSize, obstacles, gridStep, opts)
%INFLATEOBSTACLES Build a cost grid with obstacles dilated by a safety margin.
%
%   grid = inflateObstacles(gridSize, obstacles, gridStep)
%   grid = inflateObstacles(gridSize, obstacles, gridStep, opts)
%
%   GRIDSIZE  [nRows nCols]. OBSTACLES is an N-by-2 list of world-space
%   points. Returns a cost grid where
%       1  = free
%       >1 = blocked / expensive (see opts.blockedCost, opts.nearCost)
%
%   OPTS fields (all optional):
%       .hardRadius  world distance treated as impassable   (default 15)
%       .softRadius  world distance treated as expensive    (default 25)
%       .blockedCost cost inside hardRadius                 (default 10)
%       .nearCost    cost inside softRadius                 (default 5)
%       .origin      world coords of cell (1,1)             (default [0 0])
%
%   Replaces six byte-identical copies of this loop. Two things are fixed
%   relative to those copies:
%
%   1. The radii were hard-coded as 15/25 with no relation to gridStep, so
%      the same numbers meant a 5-cell margin at gridStep=5 and no margin
%      at all at gridStep=25. They are parameters now.
%   2. The old loop called findClosestObstacle once per cell, making this
%      O(rows*cols*N) with an interpreted inner loop. Here the distance to
%      the nearest obstacle is computed with a single vectorised min per
%      cell, and cells are skipped entirely when there are no obstacles.

    if nargin < 4, opts = struct(); end
    if ~isfield(opts, 'hardRadius'),  opts.hardRadius  = 15;    end
    if ~isfield(opts, 'softRadius'),  opts.softRadius  = 25;    end
    if ~isfield(opts, 'blockedCost'), opts.blockedCost = 10;    end
    if ~isfield(opts, 'nearCost'),    opts.nearCost    = 5;     end
    if ~isfield(opts, 'origin'),      opts.origin      = [0 0]; end

    nRows = gridSize(1);
    nCols = gridSize(2);
    grid  = ones(nRows, nCols);

    if isempty(obstacles) || size(obstacles, 1) == 0
        return;   % nothing to inflate; everything stays free
    end

    % World coordinates of every cell centre, as two vectors.
    xs = (0:nRows-1)' * gridStep + opts.origin(1);
    ys = (0:nCols-1)' * gridStep + opts.origin(2);

    obsX = obstacles(:, 1)';   % 1-by-N
    obsY = obstacles(:, 2)';

    hard2 = opts.hardRadius^2;
    soft2 = opts.softRadius^2;

    for r = 1:nRows
        % Squared distance from every cell in this row to every obstacle.
        dx2 = (xs(r) - obsX).^2;              % 1-by-N
        d2  = min(bsxfun(@plus, dx2, (ys - obsY).^2), [], 2);   % nCols-by-1

        rowCost = ones(nCols, 1);
        rowCost(d2 < soft2) = opts.nearCost;
        rowCost(d2 < hard2) = opts.blockedCost;
        grid(r, :) = rowCost';
    end
end
