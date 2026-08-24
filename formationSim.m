function results = formationSim(opts)
%FORMATIONSIM Communication-aware UAV formation control simulation.
%
%   results = formationSim()          % defaults
%   results = formationSim(opts)
%
%   One parameterised simulation replacing nine near-duplicate scripts
%   (Formation_Before, Formation_Stationary, Formation_ObstacleAvoidance_
%   Simple/Checkpoint/PSO, Formation_multiObj, Formation_MulitObstacle-
%   Avoidance_PSO/LAPSO and Formation_PSO_Path_Planning). Over half of
%   each of those files was byte-identical to the others, so a fix to the
%   shared controller had to be made nine times and in practice never was
%   -- which is why the same bugs survived in some copies and not others.
%
%   OPTIONS (all optional; defaults in brackets)
%     .obstacles     'none' | 'square' | 'circles'         ['circles']
%     .controller    'formation' | 'classical' | 'pso' | 'lapso'
%                    'formation' runs the gradient controller alone, with
%                    no goal-seeking term                  ['pso']
%     .guidance      'direct' | 'checkpoints' | 'planner'  ['direct']
%     .pathAlgorithm planner name for guidance='planner'   ['aStar']
%     .maxIter       iteration cap                         [500]
%     .swarmSize     number of agents                      [7]
%     .initPositions swarmSize-by-2, or 'random'           [fixed layout]
%     .destination   [x y]                                 [165 175]
%     .checkpoints   M-by-2 waypoints                      [destination]
%     .obsCenters    N-by-2 obstacle centres
%     .obsRadii      N-by-1 obstacle radii
%     .squareCenter  centre for obstacles='square'         [50 50]
%     .squareSide    side length for obstacles='square'    [20]
%     .pinAgent      index of an agent held fixed, or 0    [0]
%     .showPlots     live animation                        [false]
%     .seed          RNG seed for reproducibility          [0]
%     .startIter     warm-up before guidance engages       [50]
%     .verbose       progress printing                     [false]
%
%   RESULTS fields: .success .reason .iterations .execTime .avgDistance
%   .avgCommQuality .jamPoints .Jn .rn .swarmTrace .finalSwarm .options
%
%   See also RUNFORMATIONSIM, RUN_ALL_EXPERIMENTS.

    addProjectPaths();

    if nargin < 1, opts = struct(); end
    opts = applyDefaults(opts);

    % Reproducibility. The originals seeded nothing while randomising the
    % initial layout, the initial velocities and the PSO coefficients, so
    % no reported result could be reproduced.
    seedRandom(opts.seed);

    %% ---- Model parameters ------------------------------------------------
    h          = 1;
    n          = opts.swarmSize;
    alpha      = 1e-5;      % antenna characteristics
    delta      = 2;         % required application data rate
    beta       = alpha * (2^delta - 1);
    v          = 3;         % path loss exponent
    r0         = 5;         % reference antenna near-field
    PT         = 0.94;      % reception probability threshold
    commRange  = Inf;       % all pairs participate in the metric

    formation_speed = 1;
    travel_speed    = 0.5;

    am = 0.2;   % goal attraction gain
    bm = 1;
    a0 = 0.6;   % obstacle repulsion gain
    b0 = 20;    % influence radius around an obstacle
    bf = 0;
    af = 1;     % wall-following gain
    backstep_when_jammed = 1.2;

    JAM_PENALTY = 0.5;      % link quality multiplier when the link is jammed

    % PSO constants
    goal_w     = 1;
    obs_w      = 110;
    curr_vel_w = 0.11;
    c1         = 0.07;
    c2         = 0.13;
    v_max      = 10;        % velocity clamp, see note below
    lookAheadSamples = 10;  % LAPSO only

    grid_step = 5;
    padding   = 100;

    %% ---- State -----------------------------------------------------------
    swarm      = opts.initPositions;
    speed      = zeros(n, 2);
    prev_speed = zeros(n, 2);

    % Per-agent state. These were allocated as zeros(n) -- an n-by-n matrix
    % for n values -- in every original file, and only worked because
    % linear indexing silently addressed column 1.
    avoid_directions = zeros(n, 1);
    personal_best_values = inf(n, 1);
    personal_best_locs   = swarm;
    global_best_value    = Inf;
    global_best_loc      = mean(swarm, 1);

    swarm_obs   = zeros(0, 2);
    grid_map    = [];
    grid_origin = [0 0];

    checkpoints      = opts.checkpoints;
    checkpoint_index = 1;
    checkpoint_threshold  = 20;
    destination_threshold = 15;

    recalculate_path = false;
    path_found       = true;
    stuckNum         = 0;

    swarm_trace = zeros(opts.maxIter, n, 2);
    Jn_hist     = zeros(opts.maxIter, 1);   % pairwise mean comm quality
    rn_hist     = zeros(opts.maxIter, 1);   % pairwise mean separation
    t_hist      = zeros(opts.maxIter, 1);
    nRecorded   = 0;

    if opts.showPlots
        figHandles = setupFigures(opts);
    end

    results = struct('success', false, 'reason', 'max iterations', ...
                     'iterations', 0, 'execTime', NaN, 'avgDistance', NaN, ...
                     'avgCommQuality', NaN, 'jamPoints', 0, ...
                     'Jn', [], 'rn', [], 'swarmTrace', [], ...
                     'finalSwarm', swarm, 'options', opts);

    t0 = tic;

    %% ---- Main loop -------------------------------------------------------
    for k = 1:opts.maxIter

        swarm_trace(k, :, :) = swarm;
        nRecorded = k;

        % Reset every iteration. The originals never cleared this matrix,
        % so the jam test for agents processed later in a sweep saw a mix
        % of current and stale values from previous iterations.
        commQ = nan(n, n);

        centroid = mean(swarm, 1);

        % --- Termination -------------------------------------------------
        if checkpoint_index > size(checkpoints, 1)
            results.success = true;
            results.reason  = 'destination reached';
            break;
        end

        goalPoint = checkpoints(min(checkpoint_index, size(checkpoints,1)), :);

        % --- Swarm-wide PSO best update, ONCE per iteration ---------------
        % The originals ran this sweep inside the per-agent loop, so all n
        % particles were re-evaluated n times per step. Worse, positions
        % were written back at the bottom of that loop, so the sweep for
        % agent 3 already saw agents 1-2 moved -- a Gauss-Seidel mix that
        % made results depend on the order agents happened to be indexed.
        if k >= opts.startIter && any(strcmp(opts.controller, {'pso', 'lapso'}))
            [personal_best_values, personal_best_locs, ...
             global_best_value, global_best_loc] = ...
                updateBests(swarm, swarm_obs, goalPoint, ...
                            personal_best_values, personal_best_locs, ...
                            global_best_value, global_best_loc, ...
                            goal_w, obs_w, opts, ...
                            prev_speed, curr_vel_w, c1, c2, ...
                            lookAheadSamples);
        end

        % --- Per-agent controller ----------------------------------------
        for i = 1:n

            if opts.pinAgent > 0 && i == opts.pinAgent
                continue;   % this agent is held stationary
            end

            % --- Gradient (formation) term, over neighbours --------------
            for j = [1:(i-1), (i+1):n]
                rij = norm(swarm(i,:) - swarm(j,:));
                aij = exp(-beta * (rij/r0)^v);
                gij = rij / sqrt(rij^2 + r0^2);

                if linkIsJammed(swarm(i,:), swarm(j,:), opts, b0)
                    aij = aij * JAM_PENALTY;
                    gij = gij * JAM_PENALTY;
                end

                if aij >= PT
                    rho_ij = (-beta*v*rij^(v+2) - beta*v*(r0^2)*(rij^v) + r0^(v+2)) ...
                             * exp(-beta*(rij/r0)^v) / sqrt((rij^2 + r0^2)^3);
                else
                    rho_ij = 0;
                end

                commQ(i,j) = gij * aij;

                qi = swarm(i,:); qj = swarm(j,:);
                nd = (qi - qj) / sqrt(1 + norm(qi - qj) * formation_speed);

                speed(i,:) = speed(i,:) + rho_ij * nd * travel_speed;
            end

            % --- Guidance and obstacle avoidance ------------------------
            % This block sits OUTSIDE the neighbour loop. In the original
            % Simple/Checkpoint/multiObj files it was nested inside it, so
            % the goal and avoidance forces were each applied n-1 = 6
            % times per step and the effective goal gain was 6*am, not am.
            if k >= opts.startIter
                switch opts.controller
                    case 'classical'
                        speed(i,:) = speed(i,:) + ...
                            classicalGuidance(goalPoint, centroid, am, bm);
                        [speed(i,:), avoid_directions(i)] = ...
                            applyAvoidance(speed(i,:), swarm(i,:), goalPoint, ...
                                           swarm_obs, avoid_directions(i), ...
                                           a0, b0, bf, af);

                    case {'pso', 'lapso'}
                        % Stochastic coefficients restored. Every original
                        % PSO file had these commented out, leaving a
                        % deterministic damped linear system with no
                        % exploration -- not particle swarm optimisation.
                        r1 = rand();
                        r2 = rand();

                        newVel = curr_vel_w * prev_speed(i,:) ...
                               + c1 * r1 * (personal_best_locs(i,:) - swarm(i,:)) ...
                               + c2 * r2 * (global_best_loc - swarm(i,:));

                        % Velocity clamp restored. Without it a single step
                        % could exceed 25 units against 25-30 unit obstacle
                        % radii, letting agents tunnel clean through an
                        % obstacle between one sample and the next.
                        newVel = clampVector(newVel, v_max);

                        speed(i,:) = speed(i,:) + newVel;
                end
            end

            % --- Jam detection -------------------------------------------
            row = commQ(i, :);
            row(i) = [];                       % ignore the self entry
            if ~isempty(row) && all(row < PT)
                % Record this position as a jam point, once. The original
                % guard used ismember(pos, swarm_obs) without 'rows',
                % which is an element-wise test: an agent whose x OR y
                % matched any stored obstacle was wrongly treated as
                % already recorded.
                if isempty(swarm_obs) || ~ismember(swarm(i,:), swarm_obs, 'rows')
                    swarm_obs = [swarm_obs; swarm(i,:)];  %#ok<AGROW>

                    if strcmp(opts.guidance, 'planner')
                        [grid_map, grid_origin] = buildGridMap( ...
                            centroid, swarm_obs, opts.destination, padding, grid_step);
                        recalculate_path = true;
                    end

                    % Reset PSO memory only when the map actually changed.
                    % Formation_PSO_Path_Planning reset it on every
                    % iteration an agent was jammed, continuously wiping
                    % pbest/gbest so the swarm could never converge.
                    global_best_value    = Inf;
                    personal_best_values = inf(n, 1);
                end

                speed(i,:) = -prev_speed(i,:) * backstep_when_jammed;
            end

            % --- Integrate ------------------------------------------------
            speed(i,:) = clampVector(speed(i,:), v_max);
            swarm(i,:) = swarm(i,:) + speed(i,:) * h;
            prev_speed(i,:) = speed(i,:) * h;
            speed(i,:) = 0;
        end

        % --- Metrics, once per iteration over ALL pairs -------------------
        % The originals appended phi_rij, a loop variable holding whichever
        % neighbour happened to be last, and labelled the plot "Average
        % Communication Performance". This is the actual pairwise mean.
        upper = triu(true(n), 1);
        qVals = commQ(upper);
        qVals = qVals(~isnan(qVals));
        if isempty(qVals)
            Jn_hist(k) = NaN;
        else
            Jn_hist(k) = mean(qVals);
        end
        rn_hist(k) = meanPairDistance(swarm);
        t_hist(k)  = toc(t0);

        % --- Checkpoint advance (outside the agent loop) ------------------
        centroid = mean(swarm, 1);
        [checkpoints, checkpoint_index, personal_best_values, global_best_value] = ...
            advanceCheckpoint(checkpoints, checkpoint_index, centroid, ...
                              checkpoint_threshold, destination_threshold, ...
                              personal_best_values, global_best_value, n);

        % --- Stuck detection and replanning -------------------------------
        if strcmp(opts.guidance, 'planner')
            if norm(global_best_loc - centroid) < 5
                if stuckNum == 0
                    recalculate_path = true;
                end
                stuckNum = stuckNum + 1;
            else
                stuckNum = 0;
            end

            if ~path_found
                recalculate_path = true;
            end

            if recalculate_path
                [checkpoints, checkpoint_index, path_found] = replan( ...
                    centroid, opts, swarm_obs, grid_map, grid_origin, grid_step);
                global_best_value    = Inf;
                personal_best_values = inf(n, 1);
                recalculate_path     = false;
            end
        end

        if opts.showPlots
            plotFrame(figHandles, swarm, swarm_obs, opts, checkpoints, ...
                      checkpoint_index, t_hist(1:k), Jn_hist(1:k), rn_hist(1:k));
        end
    end

    %% ---- Results ---------------------------------------------------------
    results.execTime   = toc(t0);
    results.finalSwarm = swarm;
    results.jamPoints  = size(swarm_obs, 1);
    results.swarmTrace = swarm_trace(1:nRecorded, :, :);

    % Smooth ONCE, over the final series. The originals called smooth() on
    % the whole growing history every agent every iteration, so early
    % samples were re-smoothed thousands of times and the plotted curve was
    % an artefact of repeated smoothing rather than the data.
    results.Jn = movingAverage(Jn_hist(1:nRecorded), 5);
    results.rn = movingAverage(rn_hist(1:nRecorded), 5);

    % Metrics are measured from startIter, once the guidance has engaged.
    % Guard the early-success case: reaching the goal before startIter used
    % to yield a NEGATIVE iteration count, an avgDistance of 0 from an
    % empty loop, and a NaN comm quality, all while reporting success.
    firstMetric = min(opts.startIter, nRecorded);
    results.iterations = max(0, nRecorded - firstMetric);

    if results.iterations > 0
        results.avgDistance = meanPathLength(swarm_trace, firstMetric, nRecorded);
        window = Jn_hist(firstMetric:nRecorded);
        window = window(~isnan(window));
        if isempty(window)
            results.avgCommQuality = NaN;
        else
            results.avgCommQuality = mean(window);
        end
    else
        % Converged before the measurement window opened. Report the whole
        % run rather than a zero that would read as a real measurement.
        results.avgDistance = meanPathLength(swarm_trace, 1, nRecorded);
        window = Jn_hist(1:nRecorded);
        window = window(~isnan(window));
        if isempty(window)
            results.avgCommQuality = NaN;
        else
            results.avgCommQuality = mean(window);
        end
    end

    if opts.verbose
        fprintf(['%s/%s: %s after %d iterations, ' ...
                 'avgDist %.2f, avgJn %.4f, jamPoints %d, %.2f s\n'], ...
                opts.controller, opts.guidance, results.reason, ...
                results.iterations, results.avgDistance, ...
                results.avgCommQuality, results.jamPoints, results.execTime);
    end
end

%% ========================= helpers =====================================

function seedRandom(seed)
%SEEDRANDOM Seed the RNG portably.
%   rng() is missing from older Octave, where the generators are seeded
%   through rand('state', ...) / randn('state', ...) instead.
    try
        rng(seed);
    catch
        rand('state', seed);   %#ok<RAND>
        randn('state', seed);  %#ok<RAND>
    end
end

function opts = applyDefaults(opts)
    d = struct( ...
        'obstacles',     'circles', ...
        'controller',    'pso', ...
        'guidance',      'direct', ...
        'pathAlgorithm', 'aStar', ...
        'maxIter',       500, ...
        'swarmSize',     7, ...
        'destination',   [165, 175], ...
        'squareCenter',  [50, 50], ...
        'squareSide',    20, ...
        'pinAgent',      0, ...
        'showPlots',     false, ...
        'seed',          0, ...
        'startIter',     50, ...
        'verbose',       false);

    f = fieldnames(d);
    for i = 1:numel(f)
        if ~isfield(opts, f{i})
            opts.(f{i}) = d.(f{i});
        end
    end

    if ~isfield(opts, 'obsCenters')
        opts.obsCenters = [ 80,  85;
                           133,  95;
                           185,  80;
                           115, 205;
                           220, 175];
    end
    if ~isfield(opts, 'obsRadii')
        opts.obsRadii = [30; 25; 30; 25; 25];
    end

    if strcmp(opts.obstacles, 'none')
        opts.obsCenters = zeros(0, 2);
        opts.obsRadii   = zeros(0, 1);
    end

    if size(opts.obsCenters, 1) ~= numel(opts.obsRadii)
        error('formationSim:obstacleShape', ...
              'obsCenters has %d rows but obsRadii has %d entries.', ...
              size(opts.obsCenters, 1), numel(opts.obsRadii));
    end

    if ~isfield(opts, 'initPositions') || isempty(opts.initPositions)
        opts.initPositions = defaultLayout(opts.swarmSize);
    elseif ischar(opts.initPositions) && strcmp(opts.initPositions, 'random')
        opts.initPositions = rand(opts.swarmSize, 2) * 60;
    end

    if size(opts.initPositions, 1) ~= opts.swarmSize
        error('formationSim:swarmShape', ...
              'initPositions has %d rows but swarmSize is %d.', ...
              size(opts.initPositions, 1), opts.swarmSize);
    end

    if ~isfield(opts, 'checkpoints') || isempty(opts.checkpoints)
        opts.checkpoints = opts.destination;
    end

    validateChoice(opts.obstacles,  {'none','square','circles'},          'obstacles');
    validateChoice(opts.controller, {'formation','classical','pso','lapso'}, 'controller');
    validateChoice(opts.guidance,   {'direct','checkpoints','planner'},     'guidance');

    if opts.pinAgent > opts.swarmSize
        error('formationSim:pinAgent', ...
              'pinAgent %d exceeds swarmSize %d.', opts.pinAgent, opts.swarmSize);
    end
end

function validateChoice(value, allowed, name)
    if ~ischar(value) || ~any(strcmp(value, allowed))
        error('formationSim:badOption', ...
              'opts.%s must be one of: %s (got "%s").', ...
              name, strjoin(allowed, ', '), num2str(value));
    end
end

function p = defaultLayout(n)
    base = [ 7,  0;
             7, 30;
             0, 10;
            35, 20;
            58,  0;
            52, 13;
            52, 18];
    if n <= size(base, 1)
        p = base(1:n, :);
    else
        extra = repmat(base(end,:), n - size(base,1), 1) + ...
                (1:(n - size(base,1)))' * [5 5];
        p = [base; extra];
    end
end

function tf = linkIsJammed(pi_, pj, opts, b0)
%LINKISJAMMED True if the i-j communication link crosses a jamming region.
    tf = false;

    switch opts.obstacles
        case 'none'
            return;

        case 'square'
            tf = lineCrossesSquare(pi_, pj, opts.squareCenter, opts.squareSide);

        case 'circles'
            % size(...,1), not length(). length() returns the larger
            % dimension, so with one or two obstacles the originals looped
            % twice and indexed a row that does not exist.
            for m = 1:size(opts.obsCenters, 1)
                c = opts.obsCenters(m, :);
                r = opts.obsRadii(m);
                if norm(pi_ - c) <= r + b0
                    if lineCrossCircle(pi_, pj, c, r)
                        tf = true;
                        return;
                    end
                end
            end
    end
end

function f = classicalGuidance(goalPoint, centroid, am, bm)
%CLASSICALGUIDANCE Attraction of the swarm centroid toward the current goal.
%
%   Driving from the CENTROID rather than each agent's own position keeps
%   the formation together while it travels.
    dirVec = goalPoint - centroid;
    dist   = norm(dirVec);

    if dist < eps
        f = [0 0];   % already there; avoid 0/0
        return;
    end

    f = am * (dirVec / dist) * bm;
end

function [speedOut, avoidDir] = applyAvoidance(speedIn, pos, goalPoint, ...
                                               swarm_obs, avoidDir, a0, b0, bf, af)
%APPLYAVOIDANCE Potential-field repulsion away from the nearest jam point.
%
%   The original avoidance vector was
%       [obs_y - y, -(obs_x - x)]
%   which is the agent->obstacle vector rotated by -90 degrees: purely
%   TANGENTIAL, with no radial component at all. Agents orbited an
%   obstacle with nothing pushing them away from it, and since the
%   accompanying four-way branch assigned avoid_direction = 1 in all four
%   of its cases, they could only ever circle one way -- so an obstacle on
%   that side produced a deadlock.
%
%   Here the field is radial (push away) plus a tangential term (slide
%   around), and the tangential sign is chosen to be the way that makes
%   progress toward the goal.

    speedOut = speedIn;

    [obs, obs_dist] = findClosestObstacle(pos, swarm_obs);

    if isempty(obs) || obs_dist > b0
        avoidDir = 0;          % clear of the obstacle; forget the choice
        return;
    end

    away = pos - obs;
    if norm(away) < eps
        % Sitting exactly on the recorded point: pick an arbitrary but
        % deterministic escape direction rather than dividing by zero.
        away = [1 0];
    end
    radial = away / norm(away);

    % Two tangential options; commit to whichever heads toward the goal.
    if avoidDir == 0
        toGoal = goalPoint - pos;
        if norm(toGoal) < eps
            avoidDir = 1;
        else
            t = [-radial(2), radial(1)];
            if dot(t, toGoal) >= 0
                avoidDir = 1;
            else
                avoidDir = -1;
            end
        end
    end
    tangential = avoidDir * [-radial(2), radial(1)];

    % Strength grows as the agent closes on the obstacle.
    if abs(bf - b0) < eps
        contr = a0;            % guard the degenerate configuration
    else
        contr = a0 * (obs_dist/(bf - b0) + b0/(b0 - bf));
    end
    contr = max(0, contr);

    if obs_dist < 5
        wall_follow = af;      % hug the boundary when very close
    else
        wall_follow = 0;
    end

    speedOut = speedOut + contr * radial + (contr + wall_follow) * tangential;
end

function [pbv, pbl, gbv, gbl] = updateBests(swarm, swarm_obs, goalPoint, ...
                                            pbv, pbl, gbv, gbl, ...
                                            goal_w, obs_w, opts, ...
                                            prev_speed, curr_vel_w, c1, c2, ...
                                            lookAheadSamples)
%UPDATEBESTS Evaluate swarm fitness and update personal/global bests.
%
%   For 'lapso' the candidate positions are look-ahead samples. Unlike the
%   original LAPSO, a candidate is only allowed to become a best if it is
%   FEASIBLE -- the old code stored hypothetical positions the swarm never
%   occupied, with no feasibility check, so gbest could land inside an
%   obstacle and pull the whole swarm into it.

    n = size(swarm, 1);

    for l = 1:n
        candidates = swarm(l, :);

        if strcmp(opts.controller, 'lapso')
            look = zeros(lookAheadSamples, 2);
            for s = 1:lookAheadSamples
                stepScale = 1 + 2*rand();
                vel = curr_vel_w * prev_speed(l,:) ...
                    + c1 * rand() * (pbl(l,:) - swarm(l,:)) ...
                    + c2 * rand() * (gbl - swarm(l,:));
                look(s, :) = swarm(l,:) + stepScale * vel;
            end
            candidates = [candidates; look];
        end

        for ci = 1:size(candidates, 1)
            p = candidates(ci, :);

            if ci > 1 && ~isFeasible(p, opts)
                continue;
            end

            fitness = agentFitness(p, goalPoint, swarm_obs, goal_w, obs_w);

            if fitness < pbv(l)
                pbv(l)   = fitness;
                pbl(l,:) = p;
            end
            if fitness < gbv
                gbv = fitness;
                gbl = p;
            end
        end
    end
end

function fitness = agentFitness(p, goalPoint, swarm_obs, goal_w, obs_w)
%AGENTFITNESS Lower is better: close to the goal, far from obstacles.
    distance_to_goal = norm(p - goalPoint);

    proximity_term = 0;
    if ~isempty(swarm_obs)
        [~, d] = findClosestObstacle(p, swarm_obs);
        % Clamp below as well as above. Unclamped, log10(0) is -Inf and
        % the fitness becomes +Inf, which the priority arithmetic then
        % propagates as NaN.
        d = min(max(d, 1e-3), 70);
        proximity_term = log10(d);
    end

    fitness = goal_w * distance_to_goal - obs_w * proximity_term;
end

function tf = isFeasible(p, opts)
%ISFEASIBLE True if a candidate position lies outside every obstacle.
    tf = true;
    for m = 1:size(opts.obsCenters, 1)
        if norm(p - opts.obsCenters(m,:)) <= opts.obsRadii(m)
            tf = false;
            return;
        end
    end
end

function v = clampVector(v, vmax)
    s = norm(v);
    if s > vmax && s > 0
        v = v * (vmax / s);
    end
end

function [checkpoints, idx, pbv, gbv] = advanceCheckpoint( ...
        checkpoints, idx, centroid, cpThreshold, destThreshold, pbv, gbv, n)
%ADVANCECHECKPOINT Advance the waypoint index if the centroid has arrived.
%
%   Called once per iteration, AFTER the agent loop. The original advanced
%   the index inside the agent loop, so agents processed later in the same
%   sweep were already chasing a different waypoint than agents processed
%   earlier.

    % pbv and gbv are passed in and returned unchanged unless a waypoint
    % is actually reached, so this can never blank the PSO memory.
    if idx > size(checkpoints, 1)
        return;
    end

    if idx == size(checkpoints, 1)
        threshold = destThreshold;
    else
        threshold = cpThreshold;
    end

    if norm(checkpoints(idx,:) - centroid) < threshold
        idx = idx + 1;
        % Skip any further waypoints already satisfied.
        while idx <= size(checkpoints, 1) && ...
              norm(checkpoints(idx,:) - centroid) < threshold
            idx = idx + 1;
        end
        % Reaching a waypoint changes what the swarm is optimising for,
        % so the stale bests are cleared.
        pbv = inf(n, 1);
        gbv = Inf;
    end
end

function [grid_map, origin] = buildGridMap(centroid, swarm_obs, dest, padding, grid_step)
%BUILDGRIDMAP Occupancy grid covering the swarm, jam points and destination.
%
%   The origin is RETURNED, not discarded. The original computed min_x and
%   min_y (typically negative), used them to size the grid, then threw
%   them away -- while the planners assume cell (1,1) sits at world (0,0).
%   The search therefore ran over a region offset from the one whose
%   obstacles had been rasterised into it.

    pts = [centroid; dest];
    if ~isempty(swarm_obs)
        pts = [pts; swarm_obs];
    end

    minXY = min(pts, [], 1) - padding;
    maxXY = max(pts, [], 1) + padding;
    origin = minXY;

    nRows = max(2, ceil((maxXY(1) - minXY(1)) / grid_step) + 1);
    nCols = max(2, ceil((maxXY(2) - minXY(2)) / grid_step) + 1);
    grid_map = ones(nRows, nCols);
end

function [checkpoints, idx, path_found] = replan(centroid, opts, swarm_obs, ...
                                                 grid_map, grid_origin, grid_step)
%REPLAN Run the configured path planner from the centroid to the destination.
%
%   The destination comes from opts.destination. The original passed
%   dest_x/dest_y, which its own plotting loops had overwritten with the
%   last checkpoint's coordinates, so after any replan it planned toward
%   the wrong point.

    planner = str2func(opts.pathAlgorithm);

    % An empty grid is handled by the planners themselves (they derive an
    % extent from the problem), so a replan before any obstacle is known
    % no longer searches a 0-by-0 map and fails forever.
    path = planner(centroid, opts.destination, swarm_obs, ...
                   grid_map, grid_step, grid_origin);

    if ~isempty(path) && size(path, 1) > 0
        checkpoints = path;
        idx = 1;
        path_found = true;
    else
        checkpoints = opts.destination;
        idx = 1;
        path_found = false;
    end
end

function d = meanPairDistance(swarm)
    n = size(swarm, 1);
    if n < 2
        d = NaN;
        return;
    end
    [ii, jj] = find(triu(true(n), 1));
    d = mean(sqrt(sum((swarm(ii,:) - swarm(jj,:)).^2, 2)));
end

function avgDist = meanPathLength(trace, fromIter, toIter)
%MEANPATHLENGTH Mean distance travelled per agent between two iterations.
    if toIter <= fromIter
        avgDist = 0;
        return;
    end

    seg = trace(fromIter:toIter, :, :);
    dx  = diff(seg(:, :, 1), 1, 1);
    dy  = diff(seg(:, :, 2), 1, 1);
    perAgent = sum(sqrt(dx.^2 + dy.^2), 1);
    avgDist = mean(perAgent);
end

%% ---------------------------- plotting ---------------------------------

function figHandles = setupFigures(opts) %#ok<INUSD>
    figHandles.swarm = figure('Name', 'Swarm');
    figHandles.jn    = figure('Name', 'Communication quality');
    figHandles.rn    = figure('Name', 'Neighbour distance');
end

function plotFrame(figHandles, swarm, swarm_obs, opts, checkpoints, ...
                   checkpoint_index, t, Jn, rn)
%PLOTFRAME Redraw the live figures. Called once per ITERATION.
%
%   The originals redrew inside the agent loop with two pause(0) calls per
%   agent -- roughly 7000 forced graphics flushes per run -- and never
%   cleared figure 4, so it accumulated thousands of line objects.

    figure(figHandles.swarm); clf; hold on; axis equal;

    for m = 1:size(opts.obsCenters, 1)
        th = linspace(0, 2*pi, 60);
        plot(opts.obsCenters(m,1) + opts.obsRadii(m)*cos(th), ...
             opts.obsCenters(m,2) + opts.obsRadii(m)*sin(th), 'r-');
    end

    if ~isempty(swarm_obs)
        scatter(swarm_obs(:,1), swarm_obs(:,2), 20, 'm', 'filled');
    end

    scatter(swarm(:,1), swarm(:,2), 40, 'b', 'filled');
    plot(opts.destination(1), opts.destination(2), 'gs', ...
         'MarkerSize', 12, 'MarkerFaceColor', 'g');

    if size(checkpoints, 1) > 1
        plot(checkpoints(:,1), checkpoints(:,2), 'k:');
    end

    title(sprintf('Swarm (waypoint %d/%d)', ...
                  checkpoint_index, size(checkpoints,1)));
    hold off;

    figure(figHandles.jn); clf;
    plot(t, Jn, 'b-'); xlabel('time (s)'); ylabel('mean link quality');
    title('Average communication quality (all pairs)');

    figure(figHandles.rn); clf;
    plot(t, rn, 'b-'); xlabel('time (s)'); ylabel('mean separation');
    title('Average neighbour distance (all pairs)');

    drawnow;
end
