function results = runFormationSim(alg, obs_centers, obs_radii, showPlots, dest_pos, max_iter, seed)
%RUNFORMATIONSIM Run one formation simulation and return benchmark metrics.
%
%   results = runFormationSim(alg, obs_centers, obs_radii, showPlots, dest_pos, max_iter)
%   results = runFormationSim(..., seed)
%
%   ALG is the path-planning algorithm under test: 'a_star',
%   'jump_point_search', 'breadth_first_search', 'greedy_best_first_search',
%   'dijkstra' or 'theta_star'. Legacy names are accepted.
%
%   RESULTS fields consumed by run_all_experiments.m:
%       .algorithm .num_jam_areas .iterations .exec_time .avg_distance
%       .avg_comm_quality .jam_points .success .reason
%
%   This is now a thin adapter over formationSim. It used to be a parallel
%   reimplementation of the same simulation, which is how it came to carry
%   its own copies of the metric bugs.
%
%   Note on timing: exec_time excludes plotting, because formationSim does
%   not redraw when showPlots is false. Previously the per-iteration clf,
%   patch and drawnow calls sat inside the timed region, along with a
%   smooth() call whose result was discarded, so the recorded "execution
%   time" was overwhelmingly a rendering benchmark.

    addProjectPaths();

    if nargin < 4 || isempty(showPlots), showPlots = false;      end
    if nargin < 5 || isempty(dest_pos),  dest_pos  = [165, 175]; end
    if nargin < 6 || isempty(max_iter),  max_iter  = 2000;       end
    if nargin < 7 || isempty(seed),      seed      = 0;          end

    if size(obs_centers, 1) ~= numel(obs_radii)
        error('runFormationSim:obstacleShape', ...
              'obs_centers has %d rows but obs_radii has %d entries.', ...
              size(obs_centers, 1), numel(obs_radii));
    end

    opts = struct( ...
        'obstacles',     'circles', ...
        'controller',    'pso', ...
        'guidance',      'planner', ...
        'pathAlgorithm', plannerFunctionName(alg), ...
        'obsCenters',    obs_centers, ...
        'obsRadii',      obs_radii(:), ...
        'destination',   dest_pos, ...
        'maxIter',       max_iter, ...
        'showPlots',     showPlots, ...
        'seed',          seed, ...
        'verbose',       false);

    sim = formationSim(opts);

    results = struct( ...
        'algorithm',        alg, ...
        'num_jam_areas',    size(obs_centers, 1), ...
        'iterations',       sim.iterations, ...
        'exec_time',        sim.execTime, ...
        'avg_distance',     sim.avgDistance, ...
        'avg_comm_quality', sim.avgCommQuality, ...
        'jam_points',       sim.jamPoints, ...
        'success',          sim.success, ...
        'reason',           sim.reason);
end

function fn = plannerFunctionName(alg)
%PLANNERFUNCTIONNAME Map a benchmark algorithm name to its function.
%
%   Accepts a string scalar or a char row vector. Matching is done with a
%   switch on lower(alg) rather than ==, which on char arrays is an
%   element-wise comparison that errors outright when the two names differ
%   in length.

    alg = char(alg);

    switch lower(alg)
        case {'a_star', 'astar'}
            fn = 'aStar';
        case {'dijkstra'}
            fn = 'dijkstra';
        case {'breadth_first_search', 'bfs', 'breadthfirstsearch'}
            fn = 'breadthFirstSearch';
        case {'greedy_best_first_search', 'greedybestfirstsearch'}
            fn = 'greedyBestFirstSearch';
        case {'theta_star', 'thetastar'}
            fn = 'thetaStar';
        case {'jump_point_search', 'jps', 'jumppointsearch'}
            fn = 'jumpPointSearch';
        otherwise
            error('runFormationSim:unknownAlgorithm', ...
                  'Unknown path algorithm "%s".', alg);
    end
end
