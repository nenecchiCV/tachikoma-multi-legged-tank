function [fig, ax] = plotTachikomaWalkingPlan(planLog, options)
%PLOTTACHIKOMAWALKINGPLAN Visualize footholds, support polygons, and COM path.
%   planLog is the struct array or table produced by a kinematic-replay bench
%   of updateWalkingPlanner: per-tick body reference, margins, contacts, and
%   the foothold log. The figure shows the bird's-eye plan view with terrain
%   height contours when a terrain sampler is supplied.

arguments
    planLog struct
    options.terrain = []
    options.timeRange (1, 2) double = [0, Inf]
    options.showSupportPolygons (1, 1) logical = true
    options.fig = []
end

if isempty(options.fig)
    fig = figure('Color', 'w', 'Position', [80, 80, 1100, 700]);
else
    fig = options.fig;
    figure(fig);
end
clf(fig);
ax = axes(fig);
hold(ax, 'on');
axis(ax, 'equal');
grid(ax, 'on');
xlabel(ax, 'x [m]');
ylabel(ax, 'y [m]');
title(ax, 'walking plan: footholds, support polygons, COM reference');

if ~isempty(options.terrain)
    [xg, yg] = meshgrid(planLog.worldXRange, planLog.worldYRange);
    zg = sampleTachikomaTerrainHeight(options.terrain, xg, yg);
    contourf(ax, xg, yg, zg, 12, 'LineColor', 'none', 'FaceAlpha', 0.35);
    colorbar(ax);
end

t = planLog.time;
mask = t >= options.timeRange(1) & t <= min(options.timeRange(2), t(end));
plot(ax, planLog.bodyRefXY(mask, 1), planLog.bodyRefXY(mask, 2), 'b-', 'LineWidth', 1.6, ...
    'DisplayName', 'COM reference');
plot(ax, planLog.stabilityTarget(mask, 1), planLog.stabilityTarget(mask, 2), 'c:', ...
    'LineWidth', 1.0, 'DisplayName', 'stability target');

if isfield(planLog, 'footholdLog') && ~isempty(planLog.footholdLog)
    fl = planLog.footholdLog;
    colors = lines(4);
    for leg = 1:4
        rows = fl(:, 2) == leg;
        scatter(ax, fl(rows, 3), fl(rows, 4), 60, colors(leg, :), 'filled', ...
            'MarkerEdgeColor', 'k', 'DisplayName', sprintf('leg %d footholds', leg));
        idx = find(rows);
        for k = 1:numel(idx)
            text(ax, fl(idx(k), 3) + 0.008, fl(idx(k), 4) + 0.008, sprintf('%d', idx(k)), ...
                'FontSize', 7, 'Color', colors(leg, :) * 0.6);
        end
    end
end

if options.showSupportPolygons && isfield(planLog, 'supportPolygonAtSwing')
    polys = planLog.supportPolygonAtSwing;
    for k = 1:size(polys, 1)
        xy = polys{k, 2};
        if size(xy, 1) >= 3
            xy = xy([1:end, 1], :);
            plot(ax, xy(:, 1), xy(:, 2), '-', 'Color', [0.7, 0.7, 0.7, 0.5], 'LineWidth', 0.8, ...
                'HandleVisibility', 'off');
        end
    end
end
legend(ax, 'Location', 'southeast');
end
