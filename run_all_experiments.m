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
% Cell array of char, NOT a ["..." "..."] string array. In Octave double
% quotes produce char arrays, so the string-array literal used here
% before collapsed into the single string
% "a_stardijkstrabreadth_first_search..." with no error at all.
algorithms = {'a_star', 'dijkstra', 'breadth_first_search', ...
              'greedy_best_first_search', 'jump_point_search', 'theta_star'};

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

headers = {'Algorithm', 'Environment', 'Run', 'Seed', 'NumJamAreas', ...
           'Iterations', 'ExecTime', 'AvgDistance', 'AvgCommQuality', ...
           'JamPoints', 'Success', 'Outcome'};
data = cell(totalRuns, numel(headers));

runIdx = 1;
for a = 1:numAlgs
    for e = 1:numEnvs
        for r = 1:NUMRUNS
            seed = BASE_SEED + 100*e + r;

            fprintf('--- Run %d/%d: %s | %s | rep %d ---\n', ...
                    runIdx, totalRuns, algorithms{a}, environments(e).name, r);

            try
                res = runFormationSim(algorithms{a}, ...
                                      environments(e).obs_centers, ...
                                      environments(e).obs_radii, ...
                                      showPlots, dest_pos, max_iter, seed);
                % A run that hits the iteration cap and one that throws are
                % different failures; the CSV recorded both as all-NaN
                % before, so a crash was indistinguishable from a timeout.
                if res.success
                    outcome = 'ok';
                else
                    outcome = res.reason;
                end
            catch ME
                fprintf(2, 'ERROR in run %d (%s | %s): %s\n', runIdx, ...
                        algorithms{a}, environments(e).name, ME.message);
                res = struct('iterations', NaN, 'exec_time', NaN, ...
                             'avg_distance', NaN, 'avg_comm_quality', NaN, ...
                             'jam_points', NaN, 'success', false);
                outcome = ['error: ' ME.message];
            end

            data(runIdx, :) = { algorithms{a}, environments(e).name, r, seed, ...
                                size(environments(e).obs_centers, 1), ...
                                res.iterations, res.exec_time, ...
                                res.avg_distance, res.avg_comm_quality, ...
                                res.jam_points, double(res.success), outcome };
            runIdx = runIdx + 1;
        end
    end
end

%% ---- Save every run -------------------------------------------------
writeCsvTable('results_all_runs.csv', headers, data);
fprintf('\nSaved %d runs to results_all_runs.csv\n', totalRuns);

%% ---- Table-2 summary ------------------------------------------------
metricCols = {'Iterations', 'ExecTime', 'AvgDistance', 'AvgCommQuality', 'JamPoints'};
colOf = @(name) find(strcmp(headers, name), 1);

sumHeaders = {'Algorithm', 'N'};
for m = 1:numel(metricCols)
    sumHeaders{end+1} = [metricCols{m} '_mean'];  %#ok<SAGROW>
    sumHeaders{end+1} = [metricCols{m} '_std'];   %#ok<SAGROW>
end

algCol     = colOf('Algorithm');
successCol = colOf('Success');
sumData    = cell(numAlgs, numel(sumHeaders));

for a = 1:numAlgs
    keep = false(totalRuns, 1);
    for i = 1:totalRuns
        keep(i) = strcmp(data{i, algCol}, algorithms{a}) && data{i, successCol} == 1;
    end

    sumData{a, 1} = algorithms{a};
    % N is recorded. Without it, a reader cannot tell how many runs sit
    % behind each mean, or that some algorithms are scored on fewer
    % environments than others because they failed in the rest.
    sumData{a, 2} = sum(keep);

    for m = 1:numel(metricCols)
        vals = cell2mat(data(keep, colOf(metricCols{m})));
        vals = vals(~isnan(vals));

        if isempty(vals)
            mu = NaN; sd = NaN;
        else
            mu = mean(vals);
            % std(x, 0, 1, 'omitnan'), not std(x, 'omitnan'). std's second
            % positional argument is the weight w; the nanflag-only form
            % was not accepted until R2022a and errors before it.
            sd = std(vals, 0, 1);
        end

        sumData{a, 2 + 2*m - 1} = mu;
        sumData{a, 2 + 2*m}     = sd;
    end
end

writeCsvTable('results_table2.csv', sumHeaders, sumData);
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
envHeaders = {'Environment', 'ObstacleIndex', 'CenterX', 'CenterY', 'Radius'};
envData = {};
for e = 1:numEnvs
    for m = 1:size(environments(e).obs_centers, 1)
        envData(end+1, :) = { environments(e).name, m, ...
                              environments(e).obs_centers(m,1), ...
                              environments(e).obs_centers(m,2), ...
                              environments(e).obs_radii(m) };  %#ok<SAGROW>
    end
end
writeCsvTable(fullfile(archive, 'environments.csv'), envHeaders, envData);

fprintf('Archived this sweep to %s\n\n', archive);

%% ---- Report ---------------------------------------------------------
fprintf('%-26s %4s %12s %12s %12s\n', 'Algorithm', 'N', 'Iterations', 'AvgDist', 'AvgCommQ');
for a = 1:numAlgs
    fprintf('%-26s %4d %6.1f+-%-5.1f %6.1f+-%-5.1f %8.4f\n', ...
            sumData{a,1}, sumData{a,2}, ...
            sumData{a,3}, sumData{a,4}, ...
            sumData{a,7}, sumData{a,8}, ...
            sumData{a,9});
end
fprintf('\nNext: run compute_and_plot_radar.m\n');
