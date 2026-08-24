function tf = isPointOnSegment(x1, y1, x2, y2, x3, y3)
%ISPOINTONSEGMENT True if (X3,Y3) lies on the segment (X1,Y1)-(X2,Y2).
%
%   Checks collinearity as well as the bounding box. The two copies this
%   replaces tested only the bounding box, which accepts any point inside
%   the rectangle spanned by the endpoints whether or not it is on the
%   line, and they disagreed on NaN handling.

    if any(~isfinite([x1 y1 x2 y2 x3 y3]))
        tf = false;
        return;
    end

    % Collinearity, with a tolerance scaled to the magnitudes involved.
    cross = (x2 - x1) * (y3 - y1) - (y2 - y1) * (x3 - x1);
    tol   = 1e-9 * max(1, max(abs([x1 y1 x2 y2 x3 y3])));
    if abs(cross) > tol
        tf = false;
        return;
    end

    tf = x3 >= min(x1, x2) - tol && x3 <= max(x1, x2) + tol && ...
         y3 >= min(y1, y2) - tol && y3 <= max(y1, y2) + tol;
end
