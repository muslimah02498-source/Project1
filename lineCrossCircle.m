function isCrossing = lineCrossCircle(lineStart, lineEnd, circleCenter, circleRadius)
%LINECROSSCIRCLE True if a line SEGMENT intersects a circle.
%
%   isCrossing = lineCrossCircle(lineStart, lineEnd, circleCenter, circleRadius)
%
%   Implemented as: the segment meets the circle exactly when the closest
%   point on the segment to the centre lies within the radius. That test
%   is frame-independent, has no special cases for horizontal or vertical
%   segments, and needs no discriminant.
%
%   The previous implementation used the standard line-circle formula that
%   is only valid for a circle centred at the ORIGIN -- circleX/circleY
%   were read but never used to translate the endpoints. It then compared
%   the resulting intersection points, expressed in the circle's frame,
%   against the untranslated segment endpoints. It returned the right
%   answer for the symmetric test case in run_lineCrossCircle.m by
%   coincidence and was wrong for any off-origin circle, which is every
%   obstacle in the simulations. MATLAB's sign(0)=0 additionally forced a
%   false negative for exactly horizontal segments.

    p1 = lineStart(:)';
    p2 = lineEnd(:)';
    c  = circleCenter(:)';

    if any(~isfinite([p1, p2, c, circleRadius]))
        isCrossing = false;
        return;
    end

    d = p2 - p1;              % segment direction
    f = p1 - c;               % centre -> start
    dd = dot(d, d);

    if dd == 0
        % Degenerate segment: it is a point.
        isCrossing = norm(f) <= circleRadius;
        return;
    end

    % Parameter of the closest point on the infinite line, clamped to the
    % segment so this tests the segment rather than the line.
    t = max(0, min(1, -dot(f, d) / dd));

    closest = p1 + t * d;
    isCrossing = norm(closest - c) <= circleRadius;
end
