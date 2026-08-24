function [row, col] = worldToGrid(pos, gridStep, gridSize, origin)
%WORLDTOGRID Convert world coordinates to 1-based grid indices.
%
%   [row, col] = worldToGrid(pos, gridStep)
%   [row, col] = worldToGrid(pos, gridStep, gridSize)
%   [row, col] = worldToGrid(pos, gridStep, gridSize, origin)
%
%   POS is [x y]. Convention: row -> x, col -> y, 1-based, so that cell
%   (1,1) sits on ORIGIN (default [0 0]). This is the exact inverse of
%   gridToWorld.
%
%   If GRIDSIZE ([nRows nCols]) is supplied the result is clamped into
%   range, which is what every caller wants: a start or goal slightly
%   outside the map should snap to the edge rather than throw.
%
%   The original code used round(x/gridStep) with no +1 while its inverse
%   used (row-1)*gridStep, which shifted every planned path by one full
%   cell relative to the obstacles it was planned against.
%
%   See also GRIDTOWORLD.

    if nargin < 4 || isempty(origin)
        origin = [0, 0];
    end

    row = round((pos(1) - origin(1)) / gridStep) + 1;
    col = round((pos(2) - origin(2)) / gridStep) + 1;

    if nargin >= 3 && ~isempty(gridSize)
        row = max(1, min(row, gridSize(1)));
        col = max(1, min(col, gridSize(2)));
    end

    if nargout <= 1
        row = [row, col];
    end
end
