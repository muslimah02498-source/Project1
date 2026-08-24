%% compute_and_plot_radar.m
%
% Reproduces the paper's Figure 6 radar charts, using the SAME
% normalization method described in Section V-A:
%
%   1. For each ENVIRONMENT separately, normalize every metric across
%      the 6 algorithms to [0,1] using:
%           normalized = (x - min(x)) / (max(x) - min(x))
%   2. For metrics where LOWER is better (Iterations, ExecTime,
%      AvgDistance, JamPoints), invert with (1 - normalized) so that,
%      like in the paper, "outward = better" on every axis consistently.
%      AvgCommQuality is naturally "higher is better" so it is NOT inverted.
%   3. Average the per-environment normalized scores across all 5
%      environments to get one final [0,1] score per algorithm per metric.
%   4. Plot: one radar chart per algorithm (like Fig 6a-6f), plus one
%      combined overlay chart (like Fig 6g).
%
% REQUIRES: results_all_runs.csv (produced by run_all_experiments.m)
%           radarChart.m (in the same folder / on the path)

clear; clc;

%% ---- Load raw results ----
raw = readtable('results_all_runs.csv');

% readtable() often reads text columns back as cell arrays of char
% instead of string arrays, even if they were saved as strings. Force
% them back to string type so '==' comparisons below work correctly.
raw.Algorithm = string(raw.Algorithm);
raw.Environment = string(raw.Environment);

algorithms = unique(raw.Algorithm, 'stable');
environments = unique(raw.Environment, 'stable');

numAlgs = numel(algorithms);
numEnvs = numel(environments);

% Metric columns and whether "lower is better" (needs inverting).
% Order matches the paper's Figure 6 clockwise layout exactly:
% Iteration Efficiency (top) -> Comm. Quality -> Distance Efficiency
% -> Jam Point Avoidance -> Time Efficiency -> back to top.
metricNames   = {'Iterations', 'AvgCommQuality', 'AvgDistance', 'JamPoints', 'ExecTime'};
lowerIsBetter = [true,          false,            true,          true,       true];
axisLabels    = {'Iteration Efficiency', 'Comm. Quality', 'Distance Efficiency', ...
                  'Jam Point Avoidance', 'Time Efficiency'};

%% ---- Step 1-2: per-environment normalization ----
% normScores(algIdx, metricIdx, envIdx)
normScores = nan(numAlgs, numel(metricNames), numEnvs);

for e = 1:numEnvs
    envRows = raw(raw.Environment == environments(e), :);

    for m = 1:numel(metricNames)
        colVals = nan(numAlgs, 1);
        for a = 1:numAlgs
            r = envRows(envRows.Algorithm == algorithms(a) & envRows.Success, :);
            if ~isempty(r)
                colVals(a) = r.(metricNames{m})(1);
            end
        end

        colMin = min(colVals);
        colMax = max(colVals);
        if colMax == colMin || isnan(colMax)
            % Avoid divide-by-zero when every algorithm scored identically
            % (or all failed) in this environment - treat as no info.
            normalized = nan(numAlgs, 1);
        else
            normalized = (colVals - colMin) / (colMax - colMin);
            if lowerIsBetter(m)
                normalized = 1 - normalized;
            end
        end

        normScores(:, m, e) = normalized;
    end
end

%% ---- Step 3: average across environments ----
radarData = mean(normScores, 3, 'omitnan'); % numAlgs x numMetrics, all in [0,1]

%% ---- Save the radar-chart data table for reference ----
radarTable = array2table(radarData, 'VariableNames', metricNames);
radarTable.Algorithm = algorithms;
radarTable = radarTable(:, [end, 1:end-1]); % Algorithm column first
writetable(radarTable, 'radar_data.csv');
fprintf('Saved normalized radar-chart data to radar_data.csv\n\n');
disp(radarTable);

%% ---- Step 4a: one radar chart per algorithm (like Fig 6a-6f) ----
% Replace underscores with spaces for cleaner display names
% (e.g. "breadth_first_search" -> "breadth first search")
displayNames = strrep(algorithms, "_", " ");

for a = 1:numAlgs
    radarChart(radarData(a, :), {char(displayNames(a))}, axisLabels, ...
        sprintf('Performance Profile: %s', displayNames(a)));
end

%% ---- Step 4b: combined overlay chart (like Fig 6g) ----
radarChart(radarData, cellstr(displayNames), axisLabels, ...
    'Algorithm Performance Comparison (All Algorithms)');