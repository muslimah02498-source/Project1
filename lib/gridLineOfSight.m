function [visible, cells] = gridLineOfSight(a, b, grid)
%GRIDLINEOFSIGHT Bresenham visibility test between two grid cells.
%
%   visible          = gridLineOfSight(a, b, grid)
%   [visible, cells] = gridLineOfSight(a, b, grid)
%
%   A and B are [row col]. Returns true when every cell on the Bresenham
%   line between them is free (grid == 1). CELLS is the traversed line.
%
%   This works entirely in grid indices. The previous line-of-sight code
%   in thetaStar.m mixed frames -- it tested grid(x,y) using grid indices
%   and then passed those same indices to a world-space obstacle test, so
%   the two halves disagreed by a factor of gridStep. It also called
%   inpolygon with a single point as the polygon, which always returns
%   false, making that half of the test a constant.

    a = round(a(:)');
    b = round(b(:)');

    dRow = abs(b(1) - a(1));
    dCol = abs(b(2) - a(2));

    sRow = sign(b(1) - a(1));
    sCol = sign(b(2) - a(2));

    n = max(dRow, dCol) + 1;
    cells = zeros(n, 2);

    r = a(1);
    c = a(2);
    err = dRow - dCol;

    visible = true;

    for k = 1:n
        cells(k, :) = [r, c];

        if r < 1 || r > size(grid, 1) || c < 1 || c > size(grid, 2)
            visible = false;
            cells = cells(1:k, :);
            return;
        end
        if grid(r, c) > 1
            visible = false;
            cells = cells(1:k, :);
            return;
        end

        if r == b(1) && c == b(2)
            cells = cells(1:k, :);
            return;
        end

        e2 = 2 * err;
        if e2 > -dCol
            err = err - dCol;
            r = r + sRow;
        end
        if e2 < dRow
            err = err + dRow;
            c = c + sCol;
        end
    end
end
