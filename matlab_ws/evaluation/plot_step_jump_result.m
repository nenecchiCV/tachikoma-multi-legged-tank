function fig = plot_step_jump_result(result)
%PLOT_STEP_JUMP_RESULT Plot truth, estimates, commands, and contact metrics.

p = result.params;
cp = result.controllerParams;
t = result.time;
X = result.truth.state;
E = result.estimated.state;
mode = result.truth.mode;
N = result.truth.normalForce;
W = result.truth.wallForce;
legLen = result.truth.legLen;
legPower = result.truth.legPower;
pLimit = result.truth.pLimit;

fig = figure('Name', 'tachikoma frame step jump', 'Color', 'w', ...
    'Position', [80, 60, 1280, 820]);
tiledlayout(3, 2, 'Padding', 'compact', 'TileSpacing', 'compact');

nexttile;
plot(t, X(2, :), 'LineWidth', 1.4); hold on;
plot(t, E(2, :), '--', 'LineWidth', 1.0);
plot(t, X(8, :), ':', 'LineWidth', 0.9);
plot(t, X(12, :), ':', 'LineWidth', 0.9);
plot(t, result.truth.zRef, '-.', 'LineWidth', 0.9);
yline(p.stepHeight + p.legNom, 'k--');
grid on; ylabel('z [m]'); title('Body/foot height: truth vs estimate');
legend('body truth', 'body est', 'front foot', 'rear foot', 'z ref', 'Location', 'best');

nexttile;
plot(t, X(1, :), 'LineWidth', 1.4); hold on;
plot(t, X(7, :), 'LineWidth', 1.0);
plot(t, X(11, :), 'LineWidth', 1.0);
xline(p.stepX, 'r--', 'step');
grid on; ylabel('x [m]'); title('Forward position');
legend('body', 'front foot', 'rear foot', 'Location', 'best');

nexttile;
plot(t, X(5, :), 'LineWidth', 1.2); hold on;
plot(t, E(5, :), '--', 'LineWidth', 1.0);
plot(t, X(4, :), 'LineWidth', 1.0);
plot(t, result.truth.vDes, '-.');
grid on; ylabel('velocity [m/s]'); title('Velocities');
legend('vz truth', 'vz est', 'vx truth', 'vx ref', 'Location', 'best');

nexttile;
plot(t, legLen(1, :), 'LineWidth', 1.1); hold on;
plot(t, legLen(2, :), 'LineWidth', 1.1);
yline(p.legMin, 'k--'); yline(p.legMax, 'k--');
plot(t, result.estimated.legLen(1, :), '--', 'LineWidth', 0.8);
plot(t, result.estimated.legLen(2, :), '--', 'LineWidth', 0.8);
grid on; ylabel('leg length [m]'); title('Effective leg stroke');
legend('front truth', 'rear truth', 'min', 'max', 'front est', 'rear est', 'Location', 'best');

nexttile;
plot(t, N(1, :), 'LineWidth', 1.0); hold on;
plot(t, N(2, :), 'LineWidth', 1.0);
plot(t, W(1, :), 'LineWidth', 0.9);
plot(t, W(2, :), 'LineWidth', 0.9);
grid on; ylabel('force [N]'); xlabel('time [s]'); title('Ground normal and riser forces');
legend('N front', 'N rear', 'wall front', 'wall rear', 'Location', 'best');

nexttile;
yyaxis left;
plot(t, mode, 'LineWidth', 1.2); hold on;
ylim([0, cp.modeFault + 1]); ylabel('mode');
yyaxis right;
plot(t, legPower(1, :), 'LineWidth', 0.9); hold on;
plot(t, legPower(2, :), 'LineWidth', 0.9);
plot(t, pLimit(1, :), ':', 'LineWidth', 0.8);
ylabel('power/limit [W,N]');
grid on; xlabel('time [s]'); title('Mode and leg power/envelope');
legend('mode', 'power front', 'power rear', 'force limit front', 'Location', 'best');

sgtitle(sprintf('Step jump: success=%d, clearance=%.3f m, wall peak=%.1f N', ...
    result.evaluation.success, result.evaluation.clearanceMargin, result.evaluation.wallPeak));
end
