function [avgQ, nLinks] = avgCommQuality(positions, r0, beta, v, R, penalties)
%AVGCOMMQUALITY Mean link quality over all in-range pairs of a swarm.
%
%   avgQ            = avgCommQuality(positions, r0, beta, v, R)
%   [avgQ, nLinks]  = avgCommQuality(positions, r0, beta, v, R, penalties)
%
%   POSITIONS is N-by-2. Every unordered pair (i,j) closer than R counts
%   once. PENALTIES, if given, is an N-by-N matrix of multipliers applied
%   per link (used to model jamming, where a blocked line of sight halves
%   the link quality).
%
%   Returns NaN when no pair is in range. That distinction matters: the
%   previous implementation returned 0, which is also the quality of a
%   maximally degraded link, so "nobody in range" and "everybody jammed"
%   were indistinguishable in the results.
%
%   This is the metric the simulation should report. What it actually
%   reported was phi_rij, a loop variable overwritten on every neighbour
%   iteration and read after the loop -- i.e. the quality of one arbitrary
%   link per drone, not an average over the 21 pairs. Every published
%   "Average Communication Quality" figure came from that bug.

    n = size(positions, 1);

    if nargin < 6 || isempty(penalties)
        penalties = ones(n, n);
    end

    % Upper-triangular pair list, so each pair is counted exactly once.
    [ii, jj] = find(triu(true(n), 1));

    d = sqrt(sum((positions(ii, :) - positions(jj, :)).^2, 2));

    inRange = d <= R & isfinite(d);
    if ~any(inRange)
        avgQ   = NaN;
        nLinks = 0;
        return;
    end

    ii = ii(inRange);
    jj = jj(inRange);
    d  = d(inRange);

    q = commQuality(d, r0, beta, v);

    % Apply per-link penalties (jamming), symmetrised.
    p = penalties(sub2ind([n n], ii, jj));
    q = q .* p(:);

    avgQ   = mean(q);
    nLinks = numel(q);
end
