function cases = test_comm_quality()
%TEST_COMM_QUALITY Channel model and the pairwise average.

    cases = [ makeCase('commQuality matches the closed form',          @formula)
              makeCase('quality falls off with distance',              @monotone)
              makeCase('quality is 0 for co-located drones',           @coLocated)
              makeCase('average is over ALL pairs, not one link',      @averagesAllPairs)
              makeCase('average equals a hand-computed 3-drone value', @handComputed)
              makeCase('no pairs in range returns NaN, not 0',         @emptyIsNaN)
              makeCase('penalties reduce the average',                 @penalties) ];
end

function p = params()
    p = struct('r0', 5, 'beta', 1e-5*(2^2-1), 'v', 3);
end

function formula()
    p = params();
    r = 12;
    expected = r / sqrt(r^2 + p.r0^2) * exp(-p.beta * (r/p.r0)^p.v);
    assertClose(commQuality(r, p.r0, p.beta, p.v), expected, 1e-12, 'H(12)');
end

function monotone()
    p = params();
    % Beyond the near-field peak, quality decreases with distance.
    d = 20:10:200;
    q = commQuality(d, p.r0, p.beta, p.v);
    assertTrue(all(diff(q) < 0), 'quality should decrease with distance');
end

function coLocated()
    p = params();
    assertClose(commQuality(0, p.r0, p.beta, p.v), 0, 1e-12, 'H(0)');
end

function averagesAllPairs()
    % The core regression test. The simulation used to report phi_rij, a
    % loop variable holding whichever neighbour happened to be processed
    % last -- one arbitrary link, reported as an average. Here the mean
    % must differ from every individual link value.
    p = params();
    pos = [0 0; 10 0; 0 40; 55 25];

    avg = avgCommQuality(pos, p.r0, p.beta, p.v, Inf);

    n = size(pos, 1);
    [ii, jj] = find(triu(true(n), 1));
    links = zeros(numel(ii), 1);
    for k = 1:numel(ii)
        links(k) = commQuality(norm(pos(ii(k),:) - pos(jj(k),:)), ...
                               p.r0, p.beta, p.v);
    end

    assertClose(avg, mean(links), 1e-12, 'pairwise mean');
    assertTrue(all(abs(links - avg) > 1e-6), ...
               'test is vacuous unless every link differs from the mean');
end

function handComputed()
    p = params();
    pos = [0 0; 3 4; 0 10];    % separations 5, 10, and sqrt(9+36)=6.708...

    d12 = 5;
    d13 = 10;
    d23 = sqrt(3^2 + 6^2);

    expected = mean([commQuality(d12, p.r0, p.beta, p.v), ...
                     commQuality(d13, p.r0, p.beta, p.v), ...
                     commQuality(d23, p.r0, p.beta, p.v)]);

    assertClose(avgCommQuality(pos, p.r0, p.beta, p.v, Inf), ...
                expected, 1e-12, '3-drone average');
end

function emptyIsNaN()
    % 0 is a legal (worst) link quality, so returning 0 for "nobody in
    % range" made the two indistinguishable in the results.
    p = params();
    pos = [0 0; 1000 1000];

    avg = avgCommQuality(pos, p.r0, p.beta, p.v, 10);
    assertTrue(isnan(avg), 'out-of-range swarm should give NaN, got %g', avg);

    [~, n] = avgCommQuality(pos, p.r0, p.beta, p.v, 10);
    assertTrue(n == 0, 'link count should be 0');
end

function penalties()
    p = params();
    pos = [0 0; 10 0; 0 40];

    plain = avgCommQuality(pos, p.r0, p.beta, p.v, Inf);

    pen = ones(3, 3);
    pen(1, 2) = 0.5;   % jam one link
    jammed = avgCommQuality(pos, p.r0, p.beta, p.v, Inf, pen);

    assertTrue(jammed < plain, ...
        'jamming a link should lower the average (%g vs %g)', jammed, plain);
end
