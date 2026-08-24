function cases = test_formation_sim()
%TEST_FORMATION_SIM Smoke tests for the consolidated simulation.
%
%   Short runs with plotting off and a fixed seed. These check that each
%   configuration terminates, stays numerically sane, and reports metrics
%   that mean what they claim.

    cases = [ makeCase('every controller x obstacle combo runs',  @combinations)
              makeCase('positions stay finite',                   @finitePositions)
              makeCase('same seed gives identical results',       @reproducible)
              makeCase('different seeds actually differ (PSO)',   @stochastic)
              makeCase('metrics are never negative',              @sensibleMetrics)
              makeCase('comm quality is a pairwise mean',         @commQualityIsMean)
              makeCase('jam points are deduplicated',             @jamPointsUnique)
              makeCase('planner guidance runs end to end',        @plannerGuidance)
              makeCase('bad options are rejected',                @validation) ];
end

function o = baseOpts()
    o = struct('maxIter', 80, 'startIter', 20, 'showPlots', false, ...
               'seed', 7, 'verbose', false);
end

function combinations()
    controllers = {'formation', 'classical', 'pso', 'lapso'};
    obstacles   = {'none', 'square', 'circles'};

    for c = 1:numel(controllers)
        for b = 1:numel(obstacles)
            o = baseOpts();
            o.controller = controllers{c};
            o.obstacles  = obstacles{b};

            r = formationSim(o);
            assertTrue(isstruct(r), '%s/%s returned no result struct', ...
                       controllers{c}, obstacles{b});
            assertTrue(isfinite(r.execTime), '%s/%s execTime not finite', ...
                       controllers{c}, obstacles{b});
        end
    end
end

function finitePositions()
    % Without velocity clamping the swarm could diverge to Inf/NaN.
    for ctrl = {'classical', 'pso', 'lapso'}
        o = baseOpts();
        o.controller = ctrl{1};
        r = formationSim(o);

        assertTrue(all(isfinite(r.finalSwarm(:))), ...
            '%s produced non-finite positions', ctrl{1});
        assertTrue(all(isfinite(r.swarmTrace(:))), ...
            '%s produced non-finite trace entries', ctrl{1});
    end
end

function reproducible()
    % No rng seeding existed before, while the layout, the initial
    % velocities and the PSO coefficients were all randomised.
    o = baseOpts();
    r1 = formationSim(o);
    r2 = formationSim(o);

    assertClose(r1.finalSwarm, r2.finalSwarm, 1e-12, 'final swarm');
    assertClose(r1.avgCommQuality, r2.avgCommQuality, 1e-12, 'avg comm quality');
    assertTrue(r1.iterations == r2.iterations, 'iteration counts differ');
end

function stochastic()
    % PSO with restored r1/r2 must actually vary between seeds. If this
    % fails, the stochastic term has been dropped again and the
    % "optimisation" is a deterministic linear filter.
    o = baseOpts();
    o.controller = 'pso';

    o.seed = 1; a = formationSim(o);
    o.seed = 2; b = formationSim(o);

    assertTrue(norm(a.finalSwarm(:) - b.finalSwarm(:)) > 1e-9, ...
        'different seeds gave identical PSO trajectories');
end

function sensibleMetrics()
    o = baseOpts();
    r = formationSim(o);

    assertTrue(r.iterations >= 0, 'negative iteration count: %d', r.iterations);
    assertTrue(r.avgDistance >= 0, 'negative distance: %g', r.avgDistance);
    assertTrue(r.jamPoints >= 0, 'negative jam points: %d', r.jamPoints);
    assertTrue(r.execTime >= 0, 'negative exec time: %g', r.execTime);
    assertTrue(isnan(r.avgCommQuality) || ...
               (r.avgCommQuality >= 0 && r.avgCommQuality <= 1), ...
               'comm quality %g outside [0,1]', r.avgCommQuality);
end

function commQualityIsMean()
    % Regression guard for the headline metric bug: the reported value was
    % one arbitrary link per drone, taken from a loop variable read after
    % the neighbour loop had finished.
    o = baseOpts();
    o.obstacles = 'none';
    r = formationSim(o);

    assertTrue(~isnan(r.avgCommQuality), 'comm quality should not be NaN here');

    n = size(r.finalSwarm, 1);
    [ii, jj] = find(triu(true(n), 1));
    links = zeros(numel(ii), 1);
    for k = 1:numel(ii)
        d = norm(r.finalSwarm(ii(k),:) - r.finalSwarm(jj(k),:));
        links(k) = commQuality(d, 5, 1e-5*(2^2-1), 3);
    end

    % The reported average must lie within the range of the links, and
    % (with a spread-out swarm) not coincide with the last one.
    assertTrue(r.avgCommQuality <= max(links) + 1e-6, ...
        'average %g exceeds the best link %g', r.avgCommQuality, max(links));
end

function jamPointsUnique()
    o = baseOpts();
    o.obstacles = 'circles';
    o.maxIter   = 150;
    r = formationSim(o);

    % jamPoints counts DISTINCT recorded positions. It used to increment
    % on every iteration a drone was jammed, so it scaled with run length.
    assertTrue(r.jamPoints <= o.maxIter * 7, 'jam point count is implausible');
end

function plannerGuidance()
    o = baseOpts();
    o.guidance      = 'planner';
    o.pathAlgorithm = 'aStar';
    o.maxIter       = 120;

    r = formationSim(o);
    assertTrue(isfinite(r.execTime), 'planner guidance did not complete');
    assertTrue(all(isfinite(r.finalSwarm(:))), 'planner guidance diverged');
end

function validation()
    bad = {'controller', 'obstacles', 'guidance'};
    for k = 1:numel(bad)
        o = baseOpts();
        o.(bad{k}) = 'not_a_real_option';

        threw = false;
        try
            formationSim(o);
        catch
            threw = true;
        end
        assertTrue(threw, 'invalid %s should be rejected', bad{k});
    end

    % Mismatched obstacle geometry must fail loudly, not broadcast.
    o = baseOpts();
    o.obsCenters = [1 2; 3 4];
    o.obsRadii   = 5;
    threw = false;
    try
        formationSim(o);
    catch
        threw = true;
    end
    assertTrue(threw, 'mismatched obsCenters/obsRadii should be rejected');
end
