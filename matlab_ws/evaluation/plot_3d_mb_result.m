function fig = plot_3d_mb_result(result, outputFile)
%PLOT_3D_MB_RESULT Overview figure of one 4-leg 3-D step-jump result.
%   Panels: body position and mode, attitude, foot clearance near the edge,
%   contact/wall forces, and joint torque totals. Truth data is
%   evaluation-only.

pm = result.phaseMetrics;
ch = pm.channels;
t = ch.time;
z = result.truthBus;
pos = reshape(squeeze(z.bodyPosition.Data), 3, []);

fig = figure('Visible', 'off', 'Color', 'w', 'Position', [40 40 1150 900]);
tiledlayout(5, 1, 'Padding', 'compact', 'TileSpacing', 'compact');

nexttile; hold on; grid on;
plot(t, pos(1, :), 'DisplayName', 'x forward');
plot(t, pos(3, :), 'DisplayName', 'z up');
plot(t, ch.mode / max(ch.mode) * max(pos(3, :)), 'k:', 'DisplayName', 'mode (scaled)');
ylabel('position [m]'); legend('Location', 'best');
title(sprintf('seed %d 3D multibody step jump (modeEnd=%d)', result.seed, pm.modeEnd));

nexttile; hold on; grid on;
plot(t, rad2deg(pm.rollTrace), 'DisplayName', 'roll');
plot(t, rad2deg(pm.pitchTrace), 'DisplayName', 'pitch');
plot(t, rad2deg(pm.yawTrace), 'DisplayName', 'yaw');
ylabel('attitude [deg]'); legend('Location', 'best');

nexttile; hold on; grid on;
for leg = 1:4
    plot(t, ch.footBottomZ(leg, :), 'DisplayName', sprintf('leg %d', leg));
end
yline(0.40, 'k--', 'step top');
ylabel('foot bottom z [m]'); legend('Location', 'best');

nexttile; hold on; grid on;
for leg = 1:4
    plot(t, ch.normalForce(leg, :), 'DisplayName', sprintf('normal %d', leg));
end
for leg = 1:4
    plot(t, ch.wallX(leg, :), '--', 'DisplayName', sprintf('wallX %d', leg));
end
ylabel('force [N]'); legend('Location', 'best', 'NumColumns', 2);

nexttile; hold on; grid on;
actT = pm.actuatorTorque;
jointNames = {'hipRoll', 'hipPitch', 'knee', 'wheel'};
for j = 1:4
    tauJ = squeeze(actT(:, j, :));
    plot(t, sum(abs(tauJ), 1), 'DisplayName', jointNames{j});
end
ylabel('|torque| sum [N m]'); xlabel('time [s]'); legend('Location', 'best');

if nargin >= 2 && strlength(outputFile) > 0
    outDir = fileparts(outputFile);
    if strlength(outDir) > 0 && ~isfolder(outDir)
        mkdir(outDir);
    end
    exportgraphics(fig, outputFile, 'Resolution', 150);
end
if nargout == 0
    close(fig);
end
end
