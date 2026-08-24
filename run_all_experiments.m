%% run_all_experiments.m
%
% Reproduces the paper's full evaluation: 6 path-planning algorithms
% x 5 jamming environments = 30 simulation runs, logging the same
% 5 metrics used in Table 2:
%   1. Number of Iterations
%   2. Execution Time (s)
%   3. Average Distance Traveled
%   4. Average Communication Quality
%   5. Number of Jam Points
%
% REQUIRES all of these on your MATLAB path (same folder is easiest):
%   runFormationSim.m, aStar.m, dijkstra.m, breadthFirstSearch.m,
%   greedyBestFirstSearch.m, jumpPointSearch.m, thetaStar.m,
%   PriorityQueue.m, findClosestObstacle.m, lineCrossCircle.m
%
% OUTPUT:
%   - results_all_runs.csv    (all 30 individual runs, one row each)
%   - results_table2.csv      (averaged per algorithm, like paper's Table 2)

clear; clc;

%% ---- Define the 6 algorithms (matches paper's comparison) ----
algorithms = ["a_star", "dijkstra", "breadth_first_search", ...
              "greedyBestFirstSearch", "jump_point_search", "theta_star"];

%% ---- Define the 5 environments (1 to 5 jamming areas) ----
% Base set of 5 possible jamming-area centers/radii (subsets used below)
base_centers = [
    80, 85;
    133, 95;
    185, 80;
    115, 205;
    220, 175];
base_radii = [30; 25; 30; 25; 25];

environments = struct('name', {}, 'obs_centers', {}, 'obs_radii', {});
for n = 1:5
    environments(n).name = sprintf('%d_jamming_area(s)', n);
    environments(n).obs_centers = base_centers(1:n, :);
    environments(n).obs_radii   = base_radii(1:n);
end

dest_pos = [165, 175];
max_iter = 2000;      % safety cap per run
showPlots = true;     % watching the full animation for every run (slower)

%% ---- Run all 30 simulations ----
numAlgs = numel(algorithms);
numEnvs = numel(environments);
totalRuns = numAlgs * numEnvs;

allResults = table('Size', [totalRuns, 8], ...
    'VariableTypes', {'string','string','double','double','double','double','double','logical'}, ...
    'VariableNames', {'Algorithm','Environment','Iterations','ExecTime', ...
                       'AvgDistance','AvgCommQuality','JamPoints','Success'});

runIdx = 1;
for a = 1:numAlgs
    for e = 1:numEnvs
        fprintf('--- Run %d/%d: %s | %s ---\n', runIdx, totalRuns, ...
            algorithms(a), environments(e).name);

        try
            res = runFormationSim(algorithms(a), environments(e).obs_centers, ...
                                   environments(e).obs_radii, showPlots, dest_pos, max_iter);
        catch ME
            fprintf(2, 'ERROR in run %d (%s | %s): %s\n', runIdx, ...
                algorithms(a), environments(e).name, ME.message);
            res = struct('success', false, 'iterations', NaN, 'exec_time', NaN, ...
                          'avg_distance', NaN, 'avg_comm_quality', NaN, 'jam_points', NaN);
        end

        allResults.Algorithm(runIdx)      = algorithms(a);
        allResults.Environment(runIdx)    = environments(e).name;
        allResults.Iterations(runIdx)     = res.iterations;
        allResults.ExecTime(runIdx)       = res.exec_time;
        allResults.AvgDistance(runIdx)    = res.avg_distance;
        allResults.AvgCommQuality(runIdx) = res.avg_comm_quality;
        allResults.JamPoints(runIdx)      = res.jam_points;
        allResults.Success(runIdx)        = res.success;

        runIdx = runIdx + 1;
    end
end

%% ---- Save all 30 individual runs ----
writetable(allResults, 'results_all_runs.csv');
fprintf('\nSaved all %d individual runs to results_all_runs.csv\n', totalRuns);

%% ---- Build the Table-2-style summary (averaged per algorithm) ----
algNames = unique(allResults.Algorithm, 'stable');
summary = table('Size', [numel(algNames), 6], ...
    'VariableTypes', {'string','double','double','double','double','double'}, ...
    'VariableNames', {'Algorithm','Iterations_mean','ExecTime_mean', ...
                       'AvgDistance_mean','AvgCommQuality_mean','JamPoints_mean'});

% Also keep standard deviations, like the paper's "mean +/- std" format
summaryStd = table('Size', [numel(algNames), 5], ...
    'VariableTypes', {'double','double','double','double','double'}, ...
    'VariableNames', {'Iterations_std','ExecTime_std','AvgDistance_std', ...
                       'AvgCommQuality_std','JamPoints_std'});

for i = 1:numel(algNames)
    rows = allResults(allResults.Algorithm == algNames(i) & allResults.Success, :);

    summary.Algorithm(i)          = algNames(i);
    summary.Iterations_mean(i)    = mean(rows.Iterations, 'omitnan');
    summary.ExecTime_mean(i)      = mean(rows.ExecTime, 'omitnan');
    summary.AvgDistance_mean(i)   = mean(rows.AvgDistance, 'omitnan');
    summary.AvgCommQuality_mean(i)= mean(rows.AvgCommQuality, 'omitnan');
    summary.JamPoints_mean(i)     = mean(rows.JamPoints, 'omitnan');

    summaryStd.Iterations_std(i)    = std(rows.Iterations, 'omitnan');
    summaryStd.ExecTime_std(i)      = std(rows.ExecTime, 'omitnan');
    summaryStd.AvgDistance_std(i)   = std(rows.AvgDistance, 'omitnan');
    summaryStd.AvgCommQuality_std(i)= std(rows.AvgCommQuality, 'omitnan');
    summaryStd.JamPoints_std(i)     = std(rows.JamPoints, 'omitnan');
end

fullSummary = [summary, summaryStd];
writetable(fullSummary, 'results_table2.csv');

fprintf('\nSaved averaged Table-2-style summary to results_table2.csv\n\n');
disp(fullSummary);