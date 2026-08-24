function figHandle = radarChart(dataMatrix, seriesNames, axisLabels, chartTitle, colours)
%RADARCHART Draw a radar (spider) chart using only base graphics.
%
%   figHandle = radarChart(dataMatrix, seriesNames, axisLabels, chartTitle)
%   figHandle = radarChart(..., colours)
%
%   DATAMATRIX  N-by-M, N series (algorithms) by M axes (metrics). All
%               values must already be normalised to [0,1] with 1 = best
%               on every axis (see compute_and_plot_radar.m).
%   SERIESNAMES 1-by-N cell array of names for the legend.
%   AXISLABELS  1-by-M cell array of names printed around the chart.
%   COLOURS     optional N-by-3 RGB, so a single-series chart can be given
%               the same colour it has in the overlay chart.
%
%   Fixes over the previous version:
%     * BackgroundColor took a 4-element RGBA value. Text objects accept
%       an RGB triplet only, so this threw on the first scale label and NO
%       radar figure could be produced at all.
%     * gobjects does not exist in Octave; a numeric handle array works in
%       both.
%     * with one series, lines(1) returned the same blue every time, so
%       all six per-algorithm charts were identically coloured and could
%       not be cross-referenced against the overlay. Callers can now pass
%       the matching colour.
%     * scale labels sat along +x, straight through the interior of every
%       polygon. They are offset to a quiet part of the chart instead.

    if nargin < 5 || isempty(colours)
        colours = lines(size(dataMatrix, 1));
    end

    [numSeries, numAxes] = size(dataMatrix);
    if numAxes ~= numel(axisLabels)
        error('radarChart:shape', ...
              'dataMatrix has %d columns but %d axis labels were given.', ...
              numAxes, numel(axisLabels));
    end

    % First axis at 12 o'clock, remaining axes clockwise. The trailing
    % entry closes the polygon: theta(end) coincides with theta(1).
    theta = pi/2 - linspace(0, 2*pi, numAxes + 1);

    figHandle = figure; hold on; axis equal off;

    % --- Background rings ---
    for r = 0.2:0.2:1.0
        plot(r * cos(theta), r * sin(theta), ...
             'Color', [0.85 0.85 0.85], 'LineWidth', 0.5);
    end

    % --- Spokes ---
    for a = 1:numAxes
        plot([0, cos(theta(a))], [0, sin(theta(a))], ...
             'Color', [0.85 0.85 0.85], 'LineWidth', 0.5);
    end

    % --- Numeric scale, placed along a quiet diagonal ---
    scaleAngle = -pi/2 + pi/numAxes;   % between two spokes, not on one
    for r = 0.2:0.2:1.0
        text(r * cos(scaleAngle), r * sin(scaleAngle), sprintf('%.1f', r), ...
             'FontSize', 8, 'Color', [0.45 0.45 0.45], ...
             'HorizontalAlignment', 'center', 'VerticalAlignment', 'middle', ...
             'BackgroundColor', [1 1 1]);
    end

    % --- Axis labels ---
    labelRadius = 1.18;
    for a = 1:numAxes
        lx = labelRadius * cos(theta(a));
        ly = labelRadius * sin(theta(a));

        % Anchor outward so long labels grow away from the chart instead
        % of overrunning the axis limits and being clipped.
        if abs(lx) < 0.2
            hAlign = 'center';
        elseif lx > 0
            hAlign = 'left';
        else
            hAlign = 'right';
        end

        text(lx, ly, axisLabels{a}, 'HorizontalAlignment', hAlign, ...
             'VerticalAlignment', 'middle', 'FontSize', 10);
    end

    % --- Series ---
    legendHandles = zeros(numSeries, 1);

    for s = 1:numSeries
        vals = dataMatrix(s, :);

        % A series that failed everywhere is all-NaN and would draw
        % nothing while still claiming a legend entry.
        if all(isnan(vals))
            warning('radarChart:emptySeries', ...
                    'Series "%s" has no data and is not drawn.', ...
                    seriesNames{s});
            continue;
        end

        vals(isnan(vals)) = 0;
        vals = [vals, vals(1)];   % close the polygon

        x = vals .* cos(theta);
        y = vals .* sin(theta);

        patch(x, y, colours(s,:), 'FaceAlpha', 0.08, 'EdgeColor', 'none');
        legendHandles(s) = plot(x, y, '-', 'Color', colours(s,:), 'LineWidth', 1.8);
        plot(x, y, 'o', 'Color', colours(s,:), ...
             'MarkerFaceColor', colours(s,:), 'MarkerSize', 3);
    end

    title(chartTitle, 'FontSize', 13, 'Interpreter', 'none');

    drawn = legendHandles > 0;
    if any(drawn)
        legend(legendHandles(drawn), seriesNames(drawn), ...
               'Location', 'southoutside', 'Interpreter', 'none');
    end

    xlim([-1.75, 1.75]);
    ylim([-1.5, 1.45]);
    hold off;
end
