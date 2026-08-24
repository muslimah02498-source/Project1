function radarChart(dataMatrix, seriesNames, axisLabels, chartTitle)
% radarChart  Draw a radar (spider) chart using only base MATLAB.
%
% INPUTS:
%   dataMatrix  - N x M matrix, N = number of series (e.g. algorithms),
%                 M = number of axes (metrics). ALL VALUES MUST ALREADY
%                 BE NORMALIZED TO [0, 1], with 1 = best, 0 = worst,
%                 on every axis (see compute_radar_data.m).
%   seriesNames - 1xN string/cell array, names for the legend
%   axisLabels  - 1xM string/cell array, names printed around the chart
%   chartTitle  - string, chart title
%
% Draws each series as a closed polygon; 1.0 = outer edge, 0.0 = centre.

    [numSeries, numAxes] = size(dataMatrix);
    if numAxes ~= numel(axisLabels)
        error('Number of columns in dataMatrix must match numel(axisLabels).');
    end

    % Angle for each axis. Matches the paper's Figure 6 layout: first
    % axis straight up (12 o'clock), remaining axes going CLOCKWISE
    % around the circle (not the default counter-clockwise math direction).
    theta = pi/2 - linspace(0, 2*pi, numAxes + 1); % +1 to close the polygon

    figure; hold on; axis equal off;

    % --- Draw background grid rings at 0.2, 0.4, 0.6, 0.8, 1.0 ---
    ringLevels = 0.2:0.2:1.0;
    for r = ringLevels
        ringX = r * cos(theta);
        ringY = r * sin(theta);
        plot(ringX, ringY, 'Color', [0.85 0.85 0.85], 'LineWidth', 0.5);
    end

    % --- Numeric scale labels (0.0, 0.2, ..., 1.0), placed along a
    % horizontal line through the centre - matches the paper's Figure 6
    % style, where the scale is printed straight across the middle of
    % each chart rather than along one of the pentagon's own spokes. ---
    scaleLevels = 0:0.2:1.0;
    for r = scaleLevels
        text(r, 0, sprintf('%.1f', r), 'FontSize', 8, ...
             'Color', [0.4 0.4 0.4], 'HorizontalAlignment', 'center', ...
             'VerticalAlignment', 'bottom', 'BackgroundColor', [1 1 1 0.6]);
    end

    % --- Draw spokes (one line per axis, from centre to r=1) ---
    for a = 1:numAxes
        plot([0, cos(theta(a))], [0, sin(theta(a))], 'Color', [0.85 0.85 0.85], 'LineWidth', 0.5);
    end

    % --- Axis labels around the outside ---
    labelRadius = 1.15;
    for a = 1:numAxes
        lx = labelRadius * cos(theta(a));
        ly = labelRadius * sin(theta(a));
        text(lx, ly, axisLabels{a}, 'HorizontalAlignment', 'center', ...
             'VerticalAlignment', 'middle', 'FontSize', 10);
    end

    % --- Plot each series as a filled, semi-transparent polygon ---
    colours = lines(numSeries); % distinct colours per series
    legendHandles = gobjects(numSeries, 1);

    for s = 1:numSeries
        vals = dataMatrix(s, :);
        vals = [vals, vals(1)]; % close the polygon
        x = vals .* cos(theta);
        y = vals .* sin(theta);

        legendHandles(s) = plot(x, y, '-', 'Color', colours(s,:), 'LineWidth', 1.8);
        patch(x, y, colours(s,:), 'FaceAlpha', 0.08, 'EdgeColor', 'none');
        plot(x, y, 'o', 'Color', colours(s,:), 'MarkerFaceColor', colours(s,:), 'MarkerSize', 3);
    end

    title(chartTitle, 'FontSize', 13, 'Interpreter', 'none');
    legend(legendHandles, seriesNames, 'Location', 'bestoutside', 'Interpreter', 'none');
    xlim([-1.5, 1.5]);
    ylim([-1.4, 1.5]);
    hold off;
end