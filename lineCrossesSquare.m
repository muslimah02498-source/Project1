function isCrossing = lineCrossesSquare(lineStart, lineEnd, squareCenter, sideLength)
%LINECROSSESSQUARE True if a line segment intersects an axis-aligned square.
%
%   isCrossing = lineCrossesSquare(lineStart, lineEnd, squareCenter, sideLength)
%
%   The square is axis-aligned and centred on SQUARECENTER.
%
%   Fixes over the original:
%     * the general-case intersection test now requires all four
%       orientations to be non-zero. Previously a 0-vs-1 pair counted as
%       "different", so a touching-collinear configuration took the
%       general branch that the dedicated collinear branches below exist
%       to handle.
%     * the orientation sign convention is stated correctly. The old
%       comments labelled the returned values backwards, because the
%       expression was the negation of the conventional cross product.
%       Only inequalities were tested so results were unaffected, but the
%       labels actively misled anyone reading it.
%     * the collinear point test now checks collinearity, not just the
%       bounding box, and the NaN guard is applied consistently. The two
%       divergent copies of that helper are now one.

    x1 = lineStart(1);  y1 = lineStart(2);
    x2 = lineEnd(1);    y2 = lineEnd(2);

    if any(~isfinite([x1 y1 x2 y2 squareCenter(:)' sideLength]))
        isCrossing = false;
        return;
    end

    squareX = squareCenter(1) - sideLength/2;
    squareY = squareCenter(2) - sideLength/2;
    xMax = squareX + sideLength;
    yMax = squareY + sideLength;

    % Endpoint inside the square.
    if (x1 >= squareX && x1 <= xMax && y1 >= squareY && y1 <= yMax) || ...
       (x2 >= squareX && x2 <= xMax && y2 >= squareY && y2 <= yMax)
        isCrossing = true;
        return;
    end

    % Otherwise the segment must cross one of the four edges.
    edges = [squareX, squareY, xMax,    squareY; ...
             xMax,    squareY, xMax,    yMax;    ...
             xMax,    yMax,    squareX, yMax;    ...
             squareX, yMax,    squareX, squareY];

    for e = 1:size(edges, 1)
        if segmentsIntersect(x1, y1, x2, y2, ...
                             edges(e,1), edges(e,2), edges(e,3), edges(e,4))
            isCrossing = true;
            return;
        end
    end

    isCrossing = false;
end

function tf = segmentsIntersect(x1, y1, x2, y2, x3, y3, x4, y4)
    o1 = orientation(x1, y1, x2, y2, x3, y3);
    o2 = orientation(x1, y1, x2, y2, x4, y4);
    o3 = orientation(x3, y3, x4, y4, x1, y1);
    o4 = orientation(x3, y3, x4, y4, x2, y2);

    % General case: each segment strictly straddles the other. All four
    % orientations must be non-zero, or this is a collinear/touching case
    % belonging to the branches below.
    if o1 ~= 0 && o2 ~= 0 && o3 ~= 0 && o4 ~= 0 && o1 ~= o2 && o3 ~= o4
        tf = true;
        return;
    end

    % Collinear / touching cases.
    tf = (o1 == 0 && isPointOnSegment(x1, y1, x2, y2, x3, y3)) || ...
         (o2 == 0 && isPointOnSegment(x1, y1, x2, y2, x4, y4)) || ...
         (o3 == 0 && isPointOnSegment(x3, y3, x4, y4, x1, y1)) || ...
         (o4 == 0 && isPointOnSegment(x3, y3, x4, y4, x2, y2));
end

function orient = orientation(x1, y1, x2, y2, x3, y3)
    % Cross product of (p2-p1) x (p3-p1).
    %   +1 counter-clockwise, -1 clockwise, 0 collinear.
    value = (x2 - x1) * (y3 - y1) - (y2 - y1) * (x3 - x1);

    tol = 1e-12 * max(1, max(abs([x1 y1 x2 y2 x3 y3])));

    if value > tol
        orient = 1;
    elseif value < -tol
        orient = -1;
    else
        orient = 0;
    end
end
