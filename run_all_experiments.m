%% run_all_experiments.m
%
% Full evaluation: 6 path-planning algorithms x 5 jamming environments
% x NUMRUNS repetitions, logging the metrics used in the paper's Table 2.
%
% OUTPUT
%   results_all_runs.csv   one row per run
%   results_table2.csv     mean +/- std per algorithm
%   results/<timestamp>/   a dated copy of both, so a re-run cannot
%                          silently destroy earlier results
%
% Then run compute_and_plot_radar.m to produce the figures.

clear; clc;
addProjectPaths();

%% ---- Configuration --------------------------------------------------
algorithms = ["a_star", "dijkstra", "breadth_first_search", ...
              "greedy_best_first_search", "jump_point_search", "theta_star"];

% Repetitions per (algorithm, environment). The PSO controller is
% genuinely stochastic again, so a single run per cell measures one draw
% from a distribution. With NUMRUNS > 1 the std reported below is a
% real run-to-run spread.
NUMRUNS   = 5;
BASE_SEED = 1000;

dest_pos  = [165, 175];
max_iter  = 2000;

% Plotting is OFF for batch runs. It was on before, which put per-frame
% clf/patch/drawnow inside the timed region -- the recorded "execution
% time" was mostly rendering cost, and the whole sweep took hours.
showPlots = false;

%% ---- Environments ---------------------------------------------------
% Environment n uses the first n jamming areas.
%
% The 4th area was at [115, 205], which is beyond the destination at
% [165, 175] and never touched any trajectory: environments 3 and 4
% produced byte-identical results in all 30 rows of the previous
% results_all_runs.csv. That made env3 effectively double-weighted in
% every average and deflated the reported spread. It now sits on the
% route between the 2nd area and the goal.
base_centers = [ 80,  85;
                133,  95;
                185,  80;
                150, 140;
                220, 175];
base_radii   = [30; 25; 30; 25; 25];

numEnvs = 5;
environments = struct('name', {}, 'obs_centers', {}, 'obs_radii', {});
for n = 1:numEnvs
    environments(n).name        = sprintf('%d_jamming_area(s)', n);
    environments(n).obs_centers = base_centers(1:n, :);
    environments(n).obs_radii   = base_radii(1:n);
end

%% ---- Run the sweep --------------------------------------------------
numAlgs   = numel(algorithms);
totalRuns = numAlgs * numEnvs * NUMRUNS;

allResults = table('Size', [totalRuns, 12], ...
    'VariableTypes', {'string','string','double','double','double', ...
                      'double','double','double','double','double', ...
                      'logical','string'}, ...
    'VariableNames', {'Algorithm','Environment','Run','Seed','NumJamAreas', ...
                      'Iterations','ExecTime','AvgDistance','AvgCommQuality', ...
                      'JamPoints','Success','Outcome'});

runIdx = 1;
for a = 1:numAlgs
    for e = 1:numEnvs
        for r = 1:NUMRUNS
            seed = BASE_SEED + 100*e + r;

            fprintf('--- Run %d/%d: %s | %s | rep %d ---\n', ...
                    runIdx, totalRuns, algorithms(a), environments(e).name, r);

            try
                res = runFormationSim(algorithms(a), ...
                                      environments(e).obs_centers, ...
                                      environments(e).obs_radii, ...
                                      showPlots, dest_pos, max_iter, seed);
                % A run that hits the iteration cap and one that throws are
                % different failures; the CSV recorded both as all-NaN
                % before, so a crash was indistinguishable from a timeout.
                if res.success
                    outcome = "ok";
                else
                    outcome = string(res.reason);
                end
            catch ME
                fprintf(2, 'ERROR in run %d (%s | %s): %s\n', runIdx, ...
                        algorithms(a), environments(e).name, ME.message);
                res = struct('iterations', NaN, 'exec_time', NaN, ...
                             'avg_distance', NaN, 'avg_comm_quality', NaN, ...
                             'jam_points', NaN, 'success', false);
                outcome = "error: " + string(ME.message);
            end

            allResults.Algorithm(runIdx)      = algorithms(a);
            allResults.Environment(runIdx)    = string(environments(e).name);
            allResults.Run(runIdx)            = r;
            allResults.Seed(runIdx)           = seed;
            allResults.NumJamAreas(runIdx)    = size(environments(e).obs_centers, 1);
            allResults.Iterations(runIdx)     = res.iterations;
            allResults.ExecTime(runIdx)       = res.exec_time;
            allResults.AvgDistance(runIdx)    = res.avg_distance;
            allResults.AvgCommQuality(runIdx) = res.avg_comm_quality;
            allResults.JamPoints(runIdx)      = res.jam_points;
            allResults.Success(runIdx)        = res.success;
            allResults.Outcome(runIdx)        = outcome;

            runIdx = runIdx + 1;
        end
    end
end

%% ---- Save every run -------------------------------------------------
writetable(allResults, 'results_all_runs.csv');
fprintf('\nSaved %d runs to results_all_runs.csv\n', totalRuns);

%% ---- Table-2 summary ------------------------------------------------
metricCols = {'Iterations', 'ExecTime', 'AvgDistance', 'AvgCommQuality', 'JamPoints'};

sumVarNames = {'Algorithm', 'N'};
sumVarTypes = {'string', 'double'};
for m = 1:numel(metricCols)
    sumVarNames = [sumVarNames, {[metricCols{m} '_mean'], [metricCols{m} '_std']}]; %#ok<AGROW>
    sumVarTypes = [sumVarTypes, {'double', 'double'}];                              %#ok<AGROW>
end

summary = table('Size', [numAlgs, numel(sumVarNames)], ...
    'VariableTypes', sumVarTypes, 'VariableNames', sumVarNames);

for a = 1:numAlgs
    rows = allResults(allResults.Algorithm == algorithms(a) & allResults.Success, :);

    summary.Algorithm(a) = algorithms(a);
    % N is recorded. Without it, a reader cannot tell how many runs sit
    % behind each mean, or that some algorithms are scored on fewer
    % environments than others because they failed in the rest.
    summary.N(a) = height(rows);

    for m = 1:numel(metricCols)
        vals = rows.(metricCols{m});
        vals = vals(~isnan(vals));

        if isempty(vals)
            mu = NaN; sd = NaN;
        else
            mu = mean(vals);
            % std(x, 0, 1), not std(x, 'omitnan'). std's second positional
            % argument is the weight w, so the nanflag-only form errors
            % before R2022a; NaNs are already removed above.
            sd = std(vals, 0, 1);
        end

        summary.([metricCols{m} '_mean'])(a) = mu;
        summary.([metricCols{m} '_std'])(a)  = sd;
    end
end

writetable(summary, 'results_table2.csv');
fprintf('Saved per-algorithm summary to results_table2.csv\n');

%% ---- Archive a dated copy -------------------------------------------
% writetable used to overwrite in place, so a partially failed sweep
% destroyed the previous good results with no way back.
stamp   = datestr(now, 'yyyymmdd_HHMMSS');
archive = fullfile('results', stamp);
if ~exist(archive, 'dir')
    mkdir(archive);
end
copyfile('results_all_runs.csv', fullfile(archive, 'results_all_runs.csv'));
copyfile('results_table2.csv',   fullfile(archive, 'results_table2.csv'));

% Record the environment geometry alongside the numbers. Without it the
% CSVs cannot be reproduced from what was saved.
envName = strings(0,1); envIdx = []; envX = []; envY = []; envR = [];
for e = 1:numEnvs
    for m = 1:size(environments(e).obs_centers, 1)
        envName(end+1,1) = string(environments(e).name);   %#ok<SAGROW>
        envIdx(end+1,1)  = m;                              %#ok<SAGROW>
        envX(end+1,1)    = environments(e).obs_centers(m,1); %#ok<SAGROW>
        envY(end+1,1)    = environments(e).obs_centers(m,2); %#ok<SAGROW>
        envR(end+1,1)    = environments(e).obs_radii(m);   %#ok<SAGROW>
    end
end
envTable = table(envName, envIdx, envX, envY, envR, 'VariableNames', ...
                 {'Environment','ObstacleIndex','CenterX','CenterY','Radius'});
writetable(envTable, fullfile(archive, 'environments.csv'));

fprintf('Archived this sweep to %s\n\n', archive);

%% ---- Report ---------------------------------------------------------
disp(summary);
fprintf('\nNext: run compute_and_plot_radar.m\n');
