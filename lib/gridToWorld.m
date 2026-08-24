function coords = gridToWorld(row, col, gridStep, origin)
%GRIDTOWORLD Convert 1-based grid indices to world coordinates.
%
%   coords = gridToWorld(row, col, gridStep)
%   coords = gridToWorld(row, col, gridStep, origin)
%
%   Convention used throughout this codebase:
%       row -> x,  col -> y,  indices are 1-based.
%   Cell (1,1) sits exactly on ORIGIN (default [0 0]).
%
%   This is the exact inverse of worldToGrid up to rounding. The pair is
%   tested by tests/test_transforms.m; do not change one without the other.
%
%   ROW and COL may be arrays of matching size, in which case COORDS is
%   an N-by-2 matrix.
%
%   See also WORLDTOGRID.

    if nargin < 4 || isempty(origin)
        origin = [0, 0];
    end

    row = row(:);
    col = col(:);
    coords = [(row - 1) * gridStep + origin(1), ...
              (col - 1) * gridStep + origin(2)];
end
