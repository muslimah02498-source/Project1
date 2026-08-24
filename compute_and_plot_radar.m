%% compute_and_plot_radar.m
%
% Produces the radar charts from results_all_runs.csv.
%
% METHOD
%   1. Aggregate the repetitions of each (algorithm, environment) cell.
%   2. Per ENVIRONMENT, min-max normalise each metric across algorithms.
%   3. Invert the lower-is-better metrics so outward = better everywhere.
%   4. Average the per-environment scores across environments.
%   5. One chart per algorithm, plus a combined overlay.
%
% CHOICE OF AXES
%   The previous version used Iterations, AvgCommQuality, AvgDistance,
%   JamPoints and ExecTime. In the recorded results AvgDistance/Iterations
%   was 3.00 and ExecTime/Iterations was ~0.95 in every one of the 30 rows
%   -- the agents move at constant speed, so distance and elapsed time are
%   restatements of iteration count. Three of the five axes were one
%   quantity, which weighted the chart toward speed by a factor of three.
%
%   AvgDistance is still reported in results_all_runs.csv and Table 2. It
%   is not given its own axis here because no function of it alone can be
%   independent of Iterations. ExecTime enters as time PER ITERATION,
%   which measures the planner's computational cost rather than the run
%   length, and Reliability (success rate) is added -- genuinely
%   independent, and meaningful now that each cell is run several times.
%
% REQUIRES: results_all_runs.csv (from run_all_experiments.m)

clc;
addProjectPaths();

%% ---- Load ------------------------------------------------------------
csvFile = 'results_all_runs.csv';
if ~exist(csvFile, 'file')
    error('compute_and_plot_radar:noResults', ...
          '%s not found. Run run_all_experiments.m first.', csvFile);
end

[headers, data] = readCsvTable(csvFile);
col = @(name) findColumn(headers, name);

algorithms   = uniqueStable(data(:, col('Algorithm')));
environments = uniqueStable(data(:, col('Environment')));

numAlgs = numel(algorithms);
numEnvs = numel(environments);

fprintf('Loaded %d rows: %d algorithms x %d environments\n', ...
        size(data, 1), numAlgs, numEnvs);

%% ---- Metric definitions ---------------------------------------------
% Each metric is a function of one aggregated row-set, plus a flag for
% whether lower is better.
metricNames   = {'IterationEfficiency', 'CommQuality', 'JamPointAvoidance', ...
                 'ComputeEfficiency', 'Reliability'};
axisLabels    = {'Iteration Efficiency', 'Comm. Quality', 'Jam Point Avoidance', ...
                 'Compute Efficiency', 'Reliability'};
lowerIsBetter = [true, false, true, true, false];

%% ---- Aggregate repetitions, then normalise per environment ----------
normScores = nan(numAlgs, numel(metricNames), numEnvs);

for e = 1:numEnvs
    raw = nan(numAlgs, numel(metricNames));

    for a = 1:numAlgs
        sel = selectRows(data, col('Algorithm'), algorithms{a}, ...
                               col('Environment'), environments{e});
        if isempty(sel)
            continue;
        end

        successFlags = cell2mat(data(sel, col('Success')));
        okRows = sel(successFlags == 1);

        % Reliability uses ALL runs of the cell, including failures --
        % that is the point of the axis.
        raw(a, 5) = mean(successFlags);

        if isempty(okRows)
            continue;   % the other four metrics need a successful run
        end

        iters   = nanmeanCompat(cell2mat(data(okRows, col('Iterations'))));
        commQ   = nanmeanCompat(cell2mat(data(okRows, col('AvgCommQuality'))));
        jamPts  = nanmeanCompat(cell2mat(data(okRows, col('JamPoints'))));
        execT   = nanmeanCompat(cell2mat(data(okRows, col('ExecTime'))));

        raw(a, 1) = iters;
        raw(a, 2) = commQ;
        raw(a, 3) = jamPts;

        if iters > 0
            raw(a, 4) = execT / iters;   % seconds per iteration
        end
    end

    for m = 1:numel(metricNames)
        colVals = raw(:, m);

        colMin = min(colVals);
        colMax = max(colVals);

        % Guard both ends. The original tested isnan(colMax) but not
        % isnan(colMin); equivalent in practice, but only by accident.
        if isnan(colMin) || isnan(colMax) || colMax == colMin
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

%% ---- Average across environments ------------------------------------
radarData = nan(numAlgs, numel(metricNames));
for a = 1:numAlgs
    for m = 1:numel(metricNames)
        vals = squeeze(normScores(a, m, :));
        vals = vals(~isnan(vals));
        if ~isempty(vals)
            radarData(a, m) = mean(vals);
        end
    end
end

%% ---- Save --------------------------------------------------------------
% Columns are named by their AXIS labels, not the raw metric names. The
% old file wrote inverted efficiency scores under the raw names, so
% "ExecTime = 1" meant fastest and "JamPoints = 0" meant the most jam
% points, while AvgCommQuality was correctly not inverted -- one file
% mixing both conventions under indistinguishable headings.
outHeaders = [{'Algorithm'}, metricNames];
outData    = cell(numAlgs, numel(outHeaders));
for a = 1:numAlgs
    outData{a, 1} = algorithms{a};
    for m = 1:numel(metricNames)
        outData{a, m+1} = radarData(a, m);
    end
end
writeCsvTable('radar_data.csv', outHeaders, outData);
fprintf('Saved normalised radar data to radar_data.csv\n');
fprintf('(all columns are efficiency scores in [0,1]; 1 = best)\n\n');

fprintf('%-26s', 'Algorithm');
fprintf('%22s', axisLabels{:});
fprintf('\n');
for a = 1:numAlgs
    fprintf('%-26s', algorithms{a});
    fprintf('%22.4f', radarData(a, :));
    fprintf('\n');
end
fprintf('\n');

%% ---- Plot --------------------------------------------------------------
if ~exist('figures', 'dir')
    mkdir('figures');
end

displayNames = strrep(algorithms, '_', ' ');
palette = lines(numAlgs);

for a = 1:numAlgs
    % Each algorithm keeps its overlay colour, so the individual charts
    % can be matched against the combined one.
    f = radarChart(radarData(a, :), displayNames(a), axisLabels, ...
                   sprintf('Performance Profile: %s', displayNames{a}), ...
                   palette(a, :));
    saveFigure(f, fullfile('figures', sprintf('radar_%s.png', algorithms{a})));
end

f = radarChart(radarData, displayNames, axisLabels, ...
               'Algorithm Performance Comparison (All Algorithms)', palette);
saveFigure(f, fullfile('figures', 'radar_all.png'));

fprintf('Saved %d figures to figures/\n', numAlgs + 1);

%% ======================== local functions =============================

function idx = findColumn(headers, name)
    idx = find(strcmp(headers, name), 1);
    if isempty(idx)
        error('compute_and_plot_radar:missingColumn', ...
              'results_all_runs.csv has no "%s" column. Re-run run_all_experiments.m.', name);
    end
end

function out = uniqueStable(cellCol)
    out = {};
    for i = 1:numel(cellCol)
        v = cellCol{i};
        if ~any(strcmp(out, v))
            out{end+1} = v;  %#ok<AGROW>
        end
    end
end

function idx = selectRows(data, c1, v1, c2, v2)
    idx = [];
    for i = 1:size(data, 1)
        if strcmp(data{i, c1}, v1) && strcmp(data{i, c2}, v2)
            idx(end+1) = i;  %#ok<AGROW>
        end
    end
end

function m = nanmeanCompat(v)
    v = v(~isnan(v));
    if isempty(v)
        m = NaN;
    else
        m = mean(v);
    end
end

function saveFigure(f, filename)
    % print, not exportgraphics: exportgraphics is R2020a+ and absent from
    % Octave, while print works in both.
    try
        print(f, filename, '-dpng', '-r150');
    catch err
        warning('compute_and_plot_radar:save', ...
                'Could not save %s: %s', filename, err.message);
    end
end
