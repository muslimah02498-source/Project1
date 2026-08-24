function results = runFormationSim(path_alg, obs_centers, obs_radii, showPlots, dest_pos, max_iter)
% runFormationSim  Headless version of Formation_PSO_Path_Planning.m
%
% This function reproduces the exact control logic (gradient formation
% controller + PSO reactive navigation + path-planning deadlock
% resolution) from the original script, but wrapped as a callable
% function that returns the 5 performance metrics used in the paper's
% Table 2, instead of only printing them to the console.
%
% INPUTS:
%   path_alg    - string, one of:
%                 "a_star", "dijkstra", "breadth_first_search",
%                 "greedyBestFirstSearch", "jump_point_search", "theta_star"
%   obs_centers - Nx2 matrix of jamming-area centers [x, y]
%   obs_radii   - Nx1 vector of jamming-area radii
%   showPlots   - true/false, whether to draw the live animation
%                 (false = much faster, recommended for batch runs)
%   dest_pos    - [x, y] destination (optional, default = [165, 175])
%   max_iter    - safety cap on iterations (optional, default = 2000)
%
% OUTPUT: results struct with fields:
%   .success          - true if destination reached, false if it timed out
%   .iterations       - "Number of Iterations" metric
%   .exec_time        - "Execution Time" metric (seconds)
%   .avg_distance     - "Average Distance Traveled" metric
%   .avg_comm_quality - "Average Communication Quality" metric
%   .jam_points       - "Number of Jam Points" metric
%   .algorithm        - the algorithm name used
%   .num_jam_areas    - number of jamming areas in this environment

    if nargin < 5 || isempty(dest_pos)
        dest_pos = [165, 175];
    end
    if nargin < 6 || isempty(max_iter)
        max_iter = 2000;
    end

    %% ---- Fixed parameters (copied from Formation_PSO_Path_Planning.m) ----
    h               = 1;
    swarm_size      = 7;
    alpha           = 10^(-5);
    delta           = 2;
    beta            = alpha*(2^delta-1);
    v               = 3;
    r0              = 5;
    PT              = 0.94;
    formation_speed = 1;
    travel_speed    = 0.5;
    am = 0.2; bm = 1; a0 = 0.6; b0 = 20; bf = 0; af = 1;
    backstep_when_jammed = 1.2;
    start_iteration = 50;

    dest_x = dest_pos(1);
    dest_y = dest_pos(2);

    checkpoints = [dest_x, dest_y];
    checkpoint_index = 1;
    checkpoint_threshold = 20;
    destination_threshold = 15;

    avoid_directions = zeros(swarm_size);
    swarm_obs = [];

    stuckNum = 0;
    recalculate_path = false;
    path_found = true;

    communication_qualities = zeros(swarm_size, swarm_size);

    %% ---- Initial swarm formation (same as original script) ----
    swarm = [
         7, 0;
        7, 30;
        0, 10;
        35, 20;
        58, 0;
        52, 13;
        52, 18;
        ];

    speed = zeros(swarm_size, 2);
    prev_speed = zeros(swarm_size, 2);

    %% ---- PSO variables ----
    personal_best_values = ones(swarm_size) * 10000;
    global_best_value = 100000;
    personal_best_locs = swarm;
    global_best_loc = [0, 0];

    goal_w = 1;
    obs_w = 110;
    curr_vel_w = 0.11;
    c1 = 0.07;
    c2 = 0.13;

    %% ---- Grid map bookkeeping ----
    padding  = 100;
    grid_step = 5;
    grid_map = [];

    %% ---- Performance-indicator bookkeeping ----
    t_Elapsed = 0;
    t_at_start = 0;
    Jn = 0;
    Jn_arr = [];

    swarm_trace = zeros(max_iter, swarm_size, 2);

    tic;

    results = struct('success', false, 'iterations', NaN, 'exec_time', NaN, ...
                      'avg_distance', NaN, 'avg_comm_quality', NaN, ...
                      'jam_points', NaN, 'algorithm', path_alg, ...
                      'num_jam_areas', size(obs_centers,1));

    %% ---- Main simulation loop ----
    for k = 1:max_iter
        recalculate_path = false;
        centroid = mean(swarm);

        if showPlots
            plotFrame(k, swarm, swarm_trace, swarm_obs, obs_centers, obs_radii, ...
                      checkpoints, checkpoint_index, dest_pos, communication_qualities, PT);
        end

        swarm_trace(k, :, :) = swarm;

        % --- Check destination reached ---
        if checkpoint_index > size(checkpoints, 1)
            results.success = true;
            results.iterations = k - start_iteration;
            results.exec_time = t_Elapsed(end) - t_at_start;
            results.jam_points = size(swarm_obs, 1);

            distances = zeros(swarm_size, 1);
            for d = start_iteration+1:k
                for j = 1:swarm_size
                    prev_c = squeeze(swarm_trace(d-1, j, :));
                    curr_c = squeeze(swarm_trace(d, j, :));
                    distances(j) = distances(j) + norm(curr_c - prev_c);
                end
            end
            results.avg_distance = mean(distances);
            results.avg_comm_quality = mean(Jn_arr);
            return;
        end

        %% --- Controller loop over each drone ---
        for i = 1:swarm_size
            rho_ij = 0; phi_rij = 0; rij = 0;

            % Gradient (formation) controller
            for j = [1:(i-1), (i+1):swarm_size]
                rij = sqrt((swarm(i,1)-swarm(j,1))^2 + (swarm(i,2)-swarm(j,2))^2);
                aij = exp(-alpha*(2^delta-1)*(rij/r0)^v);
                gij = rij / sqrt(rij^2 + r0^2);

                for m = 1:size(obs_centers,1)
                    obs_center = obs_centers(m, :);
                    obs_radius = obs_radii(m);
                    if norm(swarm(i,:) - obs_center) <= obs_radius + b0
                        if lineCrossCircle(swarm(i,:), swarm(j,:), obs_center, obs_radius)
                            aij = aij * 0.5;
                            gij = gij * 0.5;
                        end
                    end
                end

                if aij >= PT
                    rho_ij = (-beta*v*rij^(v+2) - beta*v*(r0^2)*(rij^v) + r0^(v+2)) * ...
                             exp(-beta*(rij/r0)^v) / sqrt((rij^2+r0^2)^3);
                else
                    rho_ij = 0;
                end

                phi_rij = gij * aij;
                communication_qualities(i,j) = phi_rij;
                qi = swarm(i,:); qj = swarm(j,:);
                nd = (qi - qj) / sqrt(1 + norm(qi-qj) * formation_speed);

                speed(i,1) = speed(i,1) + rho_ij * nd(1) * travel_speed;
                speed(i,2) = speed(i,2) + rho_ij * nd(2) * travel_speed;
            end

            % PSO reactive navigation controller
            if k >= start_iteration
                if t_at_start == 0
                    t_at_start = t_Elapsed(end);
                end

                for l = 1:swarm_size
                    distance_to_goal = norm(checkpoints(checkpoint_index,:) - swarm(l,:));
                    proximity_to_obstacle = 0;

                    if size(swarm_obs,1) > 0
                        obs = findClosestObstacle(swarm(l,:), swarm_obs);
                        proximity_to_obstacle = norm(obs - swarm(l,:));
                        if proximity_to_obstacle > 70
                            proximity_to_obstacle = 70;
                        end
                        proximity_to_obstacle = log(proximity_to_obstacle) / log(10);
                    end

                    fitness = goal_w * distance_to_goal - obs_w * proximity_to_obstacle;

                    if fitness < personal_best_values(l)
                        personal_best_values(l) = fitness;
                        personal_best_locs(l,:) = swarm(l,:);
                    end
                    if fitness < global_best_value
                        global_best_value = fitness;
                        global_best_loc(1,:) = swarm(l,:);
                    end
                end

                new_velocity_x = curr_vel_w*prev_speed(i,1) + c1*(personal_best_locs(i,1)-swarm(i,1)) + c2*(global_best_loc(1,1)-swarm(i,1));
                new_velocity_y = curr_vel_w*prev_speed(i,2) + c1*(personal_best_locs(i,2)-swarm(i,2)) + c2*(global_best_loc(1,2)-swarm(i,2));

                speed(i,1) = speed(i,1) + new_velocity_x;
                speed(i,2) = speed(i,2) + new_velocity_y;
            end

            % Jamming detection -> register obstacle + trigger replanning
            if all(communication_qualities(i,:) < PT)
                swarm_obs = [swarm_obs; swarm(i,:)];
                global_best_value = 10000;
                personal_best_values = ones(swarm_size) * 10000;
                speed(i,:) = -prev_speed(i,:) * backstep_when_jammed;
                recalculate_path = true;
            end

            swarm(i,:) = swarm(i,:) + speed(i,:) * h;
            prev_speed(i,:) = speed(i,:) * h;
            speed(i,:) = 0;

            t_Elapsed = cat(1, t_Elapsed, toc);

            Jn = cat(1, Jn, phi_rij);
            Jn = smooth(Jn);
            if k >= start_iteration
                Jn_arr = [Jn_arr; phi_rij];
            end
        end

        %% --- Checkpoint progress check ---
        centroid = mean(swarm);
        dist_to_checkpoint = norm(checkpoints(checkpoint_index,:) - centroid);
        threshold = checkpoint_threshold;
        if checkpoint_index == size(checkpoints,1)
            threshold = destination_threshold;
        end

        if dist_to_checkpoint < threshold
            checkpoint_index = checkpoint_index + 1;
            if checkpoint_index < size(checkpoints,1)
                dist_to_next = norm(checkpoints(checkpoint_index,:) - centroid);
                if dist_to_next < threshold
                    checkpoint_index = checkpoint_index + 1;
                end
            end
            global_best_value = 10000;
            personal_best_values = ones(swarm_size) * 10000;
        end

        dist_to_gbest = norm(global_best_loc(1,:) - centroid);
        if dist_to_gbest < 5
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

        %% --- Path planning (deadlock resolution) ---
        if recalculate_path
            centroid = mean(swarm);

            % Recompute grid map bounding box using the CURRENT obstacle list
            % (must happen here, after jamming detection has updated swarm_obs,
            % not at the top of the loop using last iteration's obstacles --
            % otherwise the grid can be undersized and path_alg functions like
            % aStar index outside its bounds)
            if size(swarm_obs, 1) > 0
                min_x = min([centroid(:,1); swarm_obs(:,1); dest_pos(:,1)]) - padding;
                max_x = max([centroid(:,1); swarm_obs(:,1); dest_pos(:,1)]) + padding;
                min_y = min([centroid(:,2); swarm_obs(:,2); dest_pos(:,2)]) - padding;
                max_y = max([centroid(:,2); swarm_obs(:,2); dest_pos(:,2)]) + padding;

                num_cells_x = ceil((max_x - min_x) / grid_step);
                num_cells_y = ceil((max_y - min_y) / grid_step);
                grid_map = zeros(num_cells_x, num_cells_y);
            end

            path = [];
            switch path_alg
                case "a_star"
                    path = aStar(mean(swarm), [dest_x dest_y], swarm_obs, grid_map, grid_step);
                case "jump_point_search"
                    path = jumpPointSearch(mean(swarm), [dest_x dest_y], swarm_obs, grid_map, grid_step);
                case "dijkstra"
                    path = dijkstra(mean(swarm), [dest_x dest_y], swarm_obs, grid_map, grid_step);
                case "breadth_first_search"
                    path = breadthFirstSearch(mean(swarm), [dest_x dest_y], swarm_obs, grid_map, grid_step);
                case "theta_star"
                    path = thetaStar(mean(swarm), [dest_x dest_y], swarm_obs, grid_map, grid_step);
                case "greedyBestFirstSearch"
                    path = greedyBestFirstSearch(mean(swarm), [dest_x dest_y], swarm_obs, grid_map, grid_step);
                otherwise
                    error('Unknown path_alg: %s', path_alg);
            end

            if ~isempty(path)
                checkpoints = path;
                checkpoint_index = 1;
                path_found = true;
            else
                checkpoints = [dest_x, dest_y];
                checkpoint_index = 1;
                path_found = false;
            end

            global_best_value = 10000;
            personal_best_values = ones(swarm_size) * 10000;
        end
    end

    % If we get here, max_iter was hit without reaching the destination
    results.success = false;
    warning('runFormationSim: destination not reached within max_iter=%d for %s (%d jam areas)', ...
        max_iter, path_alg, size(obs_centers,1));
end


function plotFrame(k, swarm, swarm_trace, swarm_obs, obs_centers, obs_radii, ...
                    checkpoints, checkpoint_index, dest_pos, communication_qualities, PT)
% Minimal live-plot, only called when showPlots = true
    figure(1); clf; hold on; axis equal;
    for j = 1:size(obs_centers,1)
        theta = linspace(0, 2*pi, 50);
        x = obs_radii(j)*cos(theta) + obs_centers(j,1);
        y = obs_radii(j)*sin(theta) + obs_centers(j,2);
        patch(x, y, 'red', 'FaceAlpha', 0.3, 'EdgeColor', 'none');
    end
    scatter(swarm(:,1), swarm(:,2), 40, 'b', 'filled');
    if ~isempty(swarm_obs)
        plot(swarm_obs(:,1), swarm_obs(:,2), 'r*');
    end
    plot(checkpoints(:,1), checkpoints(:,2), 'ks--');
    plot(dest_pos(1), dest_pos(2), 'ms', 'MarkerSize', 12, 'LineWidth', 2);
    title(sprintf('Iteration %d', k));
    drawnow limitrate;
end