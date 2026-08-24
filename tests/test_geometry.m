function cases = test_geometry()
%TEST_GEOMETRY Line/circle, line/square and nearest-obstacle helpers.

    cases = [ makeCase('circle: symmetric case (the old passing one)',  @circleSymmetric)
              makeCase('circle: OFF-ORIGIN centre',                    @circleOffOrigin)
              makeCase('circle: horizontal segment',                   @circleHorizontal)
              makeCase('circle: vertical segment',                     @circleVertical)
              makeCase('circle: segment stops short of the circle',    @circleStopsShort)
              makeCase('circle: endpoint inside counts as crossing',   @circleEndpointInside)
              makeCase('circle: translation invariance',               @circleTranslation)
              makeCase('square: crossing and missing cases',           @squareBasic)
              makeCase('square: collinear along an edge',              @squareCollinear)
              makeCase('findClosestObstacle: nearest and distance',    @closestBasic)
              makeCase('findClosestObstacle: empty list is safe',      @closestEmpty) ];
end

function circleSymmetric()
    % This is the only case the original driver tested, and the one
    % configuration where the origin-only formula happened to be right.
    assertTrue(lineCrossCircle([0 0], [100 100], [50 50], 15), ...
               'diagonal through a centred circle should cross');
end

function circleOffOrigin()
    % The bug: circleX/circleY were read but never used to translate the
    % endpoints, so any circle not centred on the origin gave wrong answers.
    assertTrue(lineCrossCircle([0 100], [200 100], [120 90], 25), ...
               'horizontal segment through an off-origin circle should cross');
    assertTrue(~lineCrossCircle([0 100], [200 100], [120 40], 25), ...
               'circle well below the segment should NOT cross');
end

function circleHorizontal()
    % sign(0) == 0 in MATLAB broke the old intersection formula outright
    % for exactly horizontal segments.
    assertTrue(lineCrossCircle([0 50], [100 50], [50 55], 15), ...
               'horizontal segment near the centre should cross');
    assertTrue(~lineCrossCircle([0 50], [100 50], [50 90], 15), ...
               'horizontal segment far below should not cross');
end

function circleVertical()
    assertTrue(lineCrossCircle([50 0], [50 100], [55 50], 15), ...
               'vertical segment near the centre should cross');
    assertTrue(~lineCrossCircle([50 0], [50 100], [90 50], 15), ...
               'vertical segment far to the side should not cross');
end

function circleStopsShort()
    % The infinite LINE hits the circle; the SEGMENT does not reach it.
    assertTrue(~lineCrossCircle([0 0], [20 20], [100 100], 15), ...
               'segment ending before the circle must not report a crossing');
end

function circleEndpointInside()
    assertTrue(lineCrossCircle([50 50], [200 200], [50 50], 10), ...
               'segment starting inside the circle should cross');
end

function circleTranslation()
    % Translating the whole configuration cannot change the answer. The
    % old implementation failed this for every non-zero offset.
    offsets = [0 0; 137 -84; -260 410; 1000 1000];
    for k = 1:size(offsets, 1)
        d = offsets(k, :);
        got = lineCrossCircle([0 100]+d, [200 100]+d, [120 90]+d, 25);
        assertTrue(got, 'translation by [%g %g] changed the result', d(1), d(2));
    end
end

function squareBasic()
    assertTrue(lineCrossesSquare([0 0], [100 100], [50 50], 20), ...
               'diagonal through the square should cross');
    assertTrue(~lineCrossesSquare([0 90], [100 90], [50 50], 20), ...
               'segment passing above should not cross');
    assertTrue(~lineCrossesSquare([0 0], [20 20], [50 50], 20), ...
               'segment stopping short should not cross');
    assertTrue(lineCrossesSquare([50 50], [200 200], [50 50], 20), ...
               'segment starting inside should cross');
end

function squareCollinear()
    % Runs exactly along the bottom edge (y = 50 - 20/2 = 40).
    assertTrue(lineCrossesSquare([0 40], [100 40], [50 50], 20), ...
               'segment collinear with an edge should count as crossing');
end

function closestBasic()
    obs = [50 50; 80 60; 100 100; 120 40];

    [coords, d] = findClosestObstacle([78 58], obs);
    assertClose(coords, [80 60], 1e-12, 'nearest obstacle');
    assertClose(d, sqrt(2^2 + 2^2), 1e-12, 'distance');

    [coords, ~] = findClosestObstacle([0 0], obs);
    assertClose(coords, [50 50], 1e-12, 'nearest to origin');
end

function closestEmpty()
    % The original indexed swarm_obs(0,:) here and threw.
    [coords, d] = findClosestObstacle([10 10], []);
    assertTrue(isempty(coords), 'empty obstacle list should give empty coords');
    assertTrue(isinf(d), 'empty obstacle list should give an infinite distance');

    [coords, d] = findClosestObstacle([10 10], zeros(0, 2));
    assertTrue(isempty(coords), '0x2 obstacle list should give empty coords');
    assertTrue(isinf(d), '0x2 obstacle list should give an infinite distance');
end
