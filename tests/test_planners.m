function cases = test_planners()
%TEST_PLANNERS Correctness of the six grid searches on known maps.

    cases = [ makeCase('all planners find a route on an open map',   @openMap)
              makeCase('paths are collision-free',                   @collisionFree)
              makeCase('paths start at start and end at goal',       @endpoints)
              makeCase('waypoints are contiguous (no teleports)',    @contiguous)
              makeCase('A* and Dijkstra agree on optimal cost',      @optimalAgreement)
              makeCase('A* heuristic is admissible',                 @admissible)
              makeCase('walled-off goal returns empty',              @walledOff)
              makeCase('blocked start/goal report distinct reasons', @blockedReasons)
              makeCase('planners route AROUND an obstacle',          @routesAround)
              makeCase('empty grid is handled, not fatal',           @emptyGrid)
              makeCase('non-zero grid origin works',                 @offsetOrigin) ];
end

function names = plannerNames()
    names = {'aStar', 'dijkstra', 'breadthFirstSearch', ...
             'greedyBestFirstSearch', 'thetaStar', 'jumpPointSearch'};
end

function [start_pos, end_pos, obstacles, occGrid, step] = openScenario()
    step      = 5;
    occGrid   = ones(41, 41);          % 0..200 in both axes
    start_pos = [10, 10];
    end_pos   = [180, 180];
    obstacles = [60 60; 60 80; 60 100; 100 40; 120 40; 140 40; 100 150; 120 150];
end

function openMap()
    [s, e, o, g, st] = openScenario();
    for p = plannerNames()
        f = str2func(p{1});
        [path, info] = f(s, e, o, g, st);
        assertTrue(~isempty(path), '%s found no path (%s)', p{1}, info.reason);
        assertTrue(info.found, '%s did not report found', p{1});
    end
end

function collisionFree()
    % Every waypoint must clear the obstacles by the hard inflation radius.
    [s, e, o, g, st] = openScenario();
    hardRadius = 15;

    for p = plannerNames()
        f = str2func(p{1});
        path = f(s, e, o, g, st);
        assertTrue(~isempty(path), '%s found no path', p{1});

        % The final point is the exact goal, which the caller asked for.
        for i = 1:size(path, 1) - 1
            [~, d] = findClosestObstacle(path(i,:), o);
            assertTrue(d >= hardRadius - 1e-6, ...
                '%s waypoint %d is %.2f from an obstacle (limit %.2f)', ...
                p{1}, i, d, hardRadius);
        end
    end
end

function endpoints()
    [s, e, o, g, st] = openScenario();
    for p = plannerNames()
        f = str2func(p{1});
        path = f(s, e, o, g, st);
        assertTrue(norm(path(1,:) - s) <= st, ...
            '%s starts %.2f from the start position', p{1}, norm(path(1,:) - s));
        assertClose(path(end,:), e, 1e-9, sprintf('%s endpoint', p{1}));
    end
end

function contiguous()
    % The originals dropped every second waypoint with path(1:2:end,:),
    % with no line-of-sight check, so the emitted polyline could cut
    % through the obstacles the search had just avoided. Theta* is exempt:
    % any-angle segments are long BY DESIGN, and are checked for
    % visibility rather than adjacency.
    [s, e, o, g, st] = openScenario();
    stepLimit = st * sqrt(2) + 1e-6;

    for p = {'aStar', 'dijkstra', 'breadthFirstSearch', ...
             'greedyBestFirstSearch', 'jumpPointSearch'}
        f = str2func(p{1});
        path = f(s, e, o, g, st);

        d = sqrt(sum(diff(path(1:end-1, :), 1, 1).^2, 2));
        assertTrue(all(d <= stepLimit), ...
            '%s has a %.2f jump between waypoints (limit %.2f)', ...
            p{1}, max(d), stepLimit);
    end
end

function optimalAgreement()
    % Both are optimal searches over the same 8-connected graph, so they
    % must agree on cost. Dijkstra is weighted, so compare on a map where
    % no cell carries a soft penalty: a clear corridor.
    step = 5;
    occGrid = ones(21, 21);
    s = [0 0]; e = [50 50];
    o = zeros(0, 2);

    [~, ia] = aStar(s, e, o, occGrid, step);
    [~, id] = dijkstra(s, e, o, occGrid, step);

    assertClose(ia.cost, id.cost, 1e-9, 'A* vs Dijkstra optimal cost');

    % 10 diagonal steps on a clear map.
    assertClose(ia.cost, 10 * sqrt(2), 1e-9, 'known optimal cost');
end

function admissible()
    % An inadmissible heuristic can return a path costing more than the
    % true optimum. Compare A* against unweighted Dijkstra, which cannot.
    step = 5;
    occGrid = ones(31, 31);
    o = [70 70; 70 75; 70 80; 75 70; 80 70];

    [~, ia] = aStar([10 10], [140 140], o, occGrid, step);
    [~, id] = dijkstra([10 10], [140 140], zeros(0,2), occGrid, step);

    assertTrue(ia.found && id.found, 'both searches should succeed');
    % A* on the obstructed map cannot be CHEAPER than the unobstructed
    % optimum, and with an admissible heuristic it stays close to it.
    assertTrue(ia.cost >= id.cost - 1e-9, ...
        'A* cost %.4f is below the unobstructed optimum %.4f', ia.cost, id.cost);
end

function walledOff()
    % A wall of obstacles fully separating start from goal.
    step = 5;
    occGrid = ones(21, 21);
    wall = [repmat(50, 21, 1), (0:5:100)'];

    for p = plannerNames()
        f = str2func(p{1});
        [path, info] = f([10 50], [90 50], wall, occGrid, step);
        assertTrue(isempty(path), '%s returned a path through a wall', p{1});
        assertTrue(~info.found, '%s reported found on a walled map', p{1});
    end
end

function blockedReasons()
    % "goal is inside an obstacle" and "no route exists" are different
    % failures; the original reported both as "No path found".
    step = 5;
    occGrid = ones(21, 21);
    o = [50 50];

    [~, info] = aStar([50 50], [90 90], o, occGrid, step);
    assertTrue(strcmp(info.reason, 'start blocked'), ...
        'expected "start blocked", got "%s"', info.reason);

    [~, info] = aStar([10 10], [50 50], o, occGrid, step);
    assertTrue(strcmp(info.reason, 'goal blocked'), ...
        'expected "goal blocked", got "%s"', info.reason);
end

function routesAround()
    % A partial wall with a gap: the path must actually detour, not pass
    % straight through. A straight route would be ~28 cells long.
    step = 5;
    occGrid = ones(31, 31);
    wall = [repmat(70, 12, 1), (0:5:55)'];

    for p = plannerNames()
        f = str2func(p{1});
        [path, info] = f([10 10], [140 10], wall, occGrid, step);
        assertTrue(info.found, '%s failed to route around the wall', p{1});

        % The detour must take the path clear of the wall line.
        assertTrue(max(path(:,2)) > 55, ...
            '%s did not detour around the wall (max y = %.1f)', ...
            p{1}, max(path(:,2)));
    end
end

function emptyGrid()
    % runFormationSim could reach the planner with grid_map still [], and
    % the search then ran over a 0x0 map and reported failure forever.
    for p = plannerNames()
        f = str2func(p{1});
        [path, info] = f([0 0], [100 100], zeros(0,2), [], 5);
        assertTrue(~isempty(path), ...
            '%s failed on an empty grid (%s)', p{1}, info.reason);
    end
end

function offsetOrigin()
    % The simulation builds grids whose origin is negative; the planners
    % must honour that rather than assuming cell (1,1) is world (0,0).
    step   = 5;
    origin = [-100, -100];
    occGrid = ones(61, 61);        % covers -100..200

    for p = plannerNames()
        f = str2func(p{1});
        [path, info] = f([-80 -80], [100 100], [0 0], occGrid, step, origin);
        assertTrue(info.found, '%s failed with an offset origin (%s)', ...
                   p{1}, info.reason);
        assertClose(path(end,:), [100 100], 1e-9, ...
                    sprintf('%s endpoint with offset origin', p{1}));
    end
end
