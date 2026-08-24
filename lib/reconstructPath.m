function path = reconstructPath(parent, start, goal, gridSize)
%RECONSTRUCTPATH Walk a parent map back from GOAL to START.
%
%   path = reconstructPath(parent, start, goal, gridSize)
%
%   PARENT holds, for each cell, the linear index of its predecessor, or 0
%   for "no predecessor recorded". Returns an M-by-2 list of [row col]
%   from START to GOAL, or [] if the chain is broken.
%
%   Replaces six copies of this decode. All six were missing the index==0
%   guard: when a cell was reached without a parent ever being written,
%   the decode produced col=0 and the next iteration indexed parent(r,0),
%   throwing "Index in position 2 is 0". The guard below returns [] for
%   that case instead, which callers already handle as "no path".
%
%   A step cap is also enforced, so a corrupt parent map containing a
%   cycle fails cleanly rather than looping forever.

    path    = [];
    current = goal;
    maxSteps = gridSize(1) * gridSize(2) + 1;
    steps   = 0;

    while ~isequal(current, start)
        path = [current; path];   %#ok<AGROW> - path length is not known ahead

        idx = parent(current(1), current(2));
        if idx == 0
            % Broken chain: this cell was never given a predecessor.
            path = [];
            return;
        end

        current = [mod(idx - 1, gridSize(1)) + 1, ...
                   floor((idx - 1) / gridSize(1)) + 1];

        steps = steps + 1;
        if steps > maxSteps
            warning('reconstructPath:cycle', ...
                    'Parent map contains a cycle; no path returned.');
            path = [];
            return;
        end
    end

    path = [start; path];
end
