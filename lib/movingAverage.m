function y = movingAverage(x, span)
%MOVINGAVERAGE Centred moving average. Toolbox-free replacement for smooth().
%
%   y = movingAverage(x)          % span 5, matching smooth()'s default
%   y = movingAverage(x, span)
%
%   Matches the shrinking-window edge behaviour of the Curve Fitting
%   Toolbox's smooth(): near the ends the window shrinks symmetrically so
%   the output has the same length as the input and is not biased toward
%   zero.
%
%   Kept deliberately: smooth() belongs to the Curve Fitting Toolbox, not
%   to base MATLAB, so the original scripts failed outright for anyone
%   without that licence. This has no toolbox dependency.
%
%   Note on how the original used it: `Jn = smooth(Jn)` was called once
%   per agent per iteration on the whole growing history, so early samples
%   were re-smoothed thousands of times and the plotted curve was an
%   artefact of repeated smoothing rather than the data. Smooth once, at
%   the end, over the final series.

    if nargin < 2 || isempty(span)
        span = 5;
    end

    x = x(:);
    n = numel(x);
    y = x;

    if n == 0 || span <= 1
        return;
    end

    span = 2 * floor(span / 2) + 1;   % force odd, as smooth() does
    half = (span - 1) / 2;

    for k = 1:n
        w = min([half, k - 1, n - k]);   % symmetric shrinking window
        y(k) = mean(x(k - w : k + w));
    end
end
