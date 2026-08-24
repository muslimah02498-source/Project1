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

raw = readtable(csvFile, 'TextType', 'string');

requireColumns(raw, {'Algorithm','Environment','Success', ...
                     'Iterations','ExecTime','AvgCommQuality','JamPoints'});

algorithms   = unique(raw.Algorithm, 'stable');
environments = unique(raw.Environment, 'stable');

numAlgs = numel(algorithms);
numEnvs = numel(environments);

fprintf('Loaded %d rows: %d algorithms x %d environments\n', ...
        height(raw), numAlgs, numEnvs);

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
    cellRaw = nan(numAlgs, numel(metricNames));

    for a = 1:numAlgs
        cell_ = raw(raw.Algorithm == algorithms(a) & ...
                    raw.Environment == environments(e), :);
        if isempty(cell_)
            continue;
        end

        % Reliability uses ALL runs of the cell, including failures --
        % that is the point of the axis.
        cellRaw(a, 5) = mean(double(logical(cell_.Success)));

        ok = cell_(logical(cell_.Success), :);
        if isempty(ok)
            continue;   % the other four metrics need a successful run
        end

        iters  = mean(ok.Iterations,     'omitnan');
        commQ  = mean(ok.AvgCommQuality, 'omitnan');
        jamPts = mean(ok.JamPoints,      'omitnan');
        execT  = mean(ok.ExecTime,       'omitnan');

        cellRaw(a, 1) = iters;
        cellRaw(a, 2) = commQ;
        cellRaw(a, 3) = jamPts;

        if iters > 0
            cellRaw(a, 4) = execT / iters;   % seconds per iteration
        end
    end

    for m = 1:numel(metricNames)
        colVals = cellRaw(:, m);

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
radarTable = array2table(radarData, 'VariableNames', metricNames);
radarTable.Algorithm = algorithms;
radarTable = radarTable(:, [end, 1:end-1]);   % Algorithm column first
writetable(radarTable, 'radar_data.csv');
fprintf('Saved normalised radar data to radar_data.csv\n');
fprintf('(all columns are efficiency scores in [0,1]; 1 = best)\n\n');

disp(radarTable);

%% ---- Plot --------------------------------------------------------------
if ~exist('figures', 'dir')
    mkdir('figures');
end

displayNames = strrep(algorithms, "_", " ");
palette = lines(numAlgs);

for a = 1:numAlgs
    % Each algorithm keeps its overlay colour, so the individual charts
    % can be matched against the combined one.
    f = radarChart(radarData(a, :), cellstr(displayNames(a)), axisLabels, ...
                   sprintf('Performance Profile: %s', displayNames(a)), ...
                   palette(a, :));
    saveFigure(f, fullfile('figures', sprintf('radar_%s.png', algorithms(a))));
end

f = radarChart(radarData, cellstr(displayNames), axisLabels, ...
               'Algorithm Performance Comparison (All Algorithms)', palette);
saveFigure(f, fullfile('figures', 'radar_all.png'));

fprintf('Saved %d figures to figures/\n', numAlgs + 1);

%% ======================== local functions =============================

function requireColumns(t, names)
%REQUIRECOLUMNS Fail early and clearly if the results file is stale.
    missing = names(~ismember(names, t.Properties.VariableNames));
    if ~isempty(missing)
        error('compute_and_plot_radar:missingColumn', ...
              ['results_all_runs.csv is missing: %s\n' ...
               'Re-run run_all_experiments.m to regenerate it.'], ...
              strjoin(missing, ', '));
    end
end

function saveFigure(f, filename)
    % exportgraphics gives tighter margins than print, but is R2020a+.
    try
        exportgraphics(f, filename, 'Resolution', 150);
    catch
      try
        print(f, filename, '-dpng', '-r150');
      catch err
        warning('compute_and_plot_radar:save', ...
                'Could not save %s: %s', filename, err.message);
      end
    end
end
