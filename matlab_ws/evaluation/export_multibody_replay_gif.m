function outputFile = export_multibody_replay_gif(resultFile, outputFile, tRange, fps)
%EXPORT_MULTIBODY_REPLAY_GIF Export a planar replay of a multibody result.
%   The replay uses evaluation-only truth after the simulation. It is a report
%   artifact and does not share state with estimator or controller.

if nargin < 1 || isempty(resultFile)
    resultFile = 'tmp/stage3_batch/full_prod_s4.mat';
end
if nargin < 2 || isempty(outputFile)
    outputFile = 'docs/plan/assets/stage3_g2_seed4_replay.gif';
end
if nargin < 3 || isempty(tRange)
    tRange = [3.85, 5.45];
end
if nargin < 4 || isempty(fps)
    fps = 20;
end

rootDir = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(rootDir, 'plant'));
data = load(resultFile, 'result');
result = data.result;
p = tachikomaFrameParams();
raw = result.sensRaw;
t = result.time(:).';
idx = find(t >= tRange(1) & t <= tRange(2));
if isempty(idx)
    error('export_multibody_replay_gif:emptyRange', 'No samples in the requested time range.');
end
stride = max(1, round((1 / median(diff(t))) / fps));
idx = idx(1:stride:end);

fig = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 900 430]);
ax = axes('Parent', fig);
hold(ax, 'on');
axis(ax, 'equal');
xlim(ax, [2.1, 4.15]);
ylim(ax, [0.0, 1.25]);
xlabel(ax, 'x [m]');
ylabel(ax, 'z [m]');
title(ax, 'Stage 3 planar multibody G2 replay (seed 4)');
grid(ax, 'on');

rectangle('Position', [-0.5, -0.08, 3.5, 0.08], 'FaceColor', [0.45 0.45 0.45], 'EdgeColor', 'none');
rectangle('Position', [p.stepX, 0, 1.7, p.stepHeight], 'FaceColor', [0.65 0.55 0.40], 'EdgeColor', 'none');
plot([p.stepX, p.stepX], [0, 0.9], 'k--', 'LineWidth', 0.8);
bodyPlot = plot(nan, nan, 'b-', 'LineWidth', 8);
hipPlot = plot(nan, nan, 'ko', 'MarkerSize', 4, 'MarkerFaceColor', 'k');
frontLegPlot = plot(nan, nan, 'g-', 'LineWidth', 4);
rearLegPlot = plot(nan, nan, 'Color', [0.0 0.45 0.2], 'LineWidth', 4);
frontWheelPlot = rectangle('Position', [0 0 0.01 0.01], 'Curvature', [1 1], 'FaceColor', [0.08 0.08 0.08], 'EdgeColor', 'none');
rearWheelPlot = rectangle('Position', [0 0 0.01 0.01], 'Curvature', [1 1], 'FaceColor', [0.08 0.08 0.08], 'EdgeColor', 'none');
timeText = text(2.15, 1.15, '', 'FontSize', 12);

outDir = fileparts(outputFile);
if ~isempty(outDir) && ~isfolder(outDir)
    mkdir(outDir);
end
for k = 1:numel(idx)
    ii = idx(k);
    x = raw(1, ii);
    z = raw(3, ii);
    theta = raw(5, ii);
    ct = cos(theta);
    st = sin(theta);
    hipF = [x + p.hipX * ct, z + p.hipX * st];
    hipR = [x - p.hipX * ct, z - p.hipX * st];
    footF = [raw(17, ii), raw(18, ii)];
    footR = [raw(21, ii), raw(22, ii)];
    set(bodyPlot, 'XData', [hipR(1), hipF(1)], 'YData', [hipR(2), hipF(2)]);
    set(hipPlot, 'XData', [hipR(1), hipF(1)], 'YData', [hipR(2), hipF(2)]);
    set(frontLegPlot, 'XData', [hipF(1), footF(1)], 'YData', [hipF(2), footF(2)]);
    set(rearLegPlot, 'XData', [hipR(1), footR(1)], 'YData', [hipR(2), footR(2)]);
    r = p.footRadius;
    set(frontWheelPlot, 'Position', [footF(1)-r, footF(2)-r, 2*r, 2*r]);
    set(rearWheelPlot, 'Position', [footR(1)-r, footR(2)-r, 2*r, 2*r]);
    set(timeText, 'String', sprintf('t = %.2f s', t(ii)));
    drawnow;
    frame = getframe(fig);
    [A, map] = rgb2ind(frame.cdata, 128);
    if k == 1
        imwrite(A, map, outputFile, 'gif', 'LoopCount', inf, 'DelayTime', 1 / fps);
    else
        imwrite(A, map, outputFile, 'gif', 'WriteMode', 'append', 'DelayTime', 1 / fps);
    end
end
close(fig);
fprintf('Replay GIF written: %s\n', outputFile);
end
