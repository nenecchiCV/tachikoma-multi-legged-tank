function report = runSimToSimComparison(isaacTracePath, simscapeTrace, outputDir, options)
%RUNSIMTOSIMCOMPARISON Record the Isaac/Simscape standing response difference.
%   Loads the Isaac Lab trace JSON written by eval_tachikoma_standing.py and
%   the Simscape MIL trace from run_tachikoma_rl_standing (a result struct,
%   a trace struct, or a .mat path containing either), converts both to the
%   common robot-frame convention, runs compareSimToSimResponse, and writes
%   the issue-#52 evidence: JSON report, markdown summary, comparison figure,
%   and the normalized per-simulator trace files.

arguments
    isaacTracePath (1, :) char
    simscapeTrace
    outputDir (1, :) char = fullfile(fileparts(fileparts(fileparts(mfilename('fullpath')))), ...
        'output', 'validation')
    options.duration (1, 1) double = inf
    options.writeEvidence (1, 1) logical = true
    options.tag (1, :) char = 'stage2_simtosim'
end

if ~isfolder(outputDir)
    mkdir(outputDir);
end

% --- load and normalize the Isaac trace --------------------------------------
raw = jsondecode(fileread(isaacTracePath));
isaac = struct();
isaac.time = asMatrixColumn(raw.time);
nI = numel(isaac.time);
isaac.bodyPosition = asNumericRows(raw.bodyPosition, 3, nI);
quat = asNumericRows(raw.bodyQuatWxyz, 4, nI);
isaac.bodyEuler = zeros(nI, 3);
for k = 1:nI
    R = quatToRotationMatrix3D(quat(k, :).');
    isaac.bodyEuler(k, :) = rotationMatrixToEuler3D(R).';
end
isaac.jointPosition = asNumericRows(raw.jointPositionLogicalLegMajor, 12, nI);

% --- normalize the Simscape trace --------------------------------------------
if ischar(simscapeTrace) || isstring(simscapeTrace)
    loaded = load(simscapeTrace);
    if isfield(loaded, 'result')
        simscapeTrace = loaded.result;
    elseif isfield(loaded, 'trace')
        simscapeTrace = loaded.trace;
    else
        fns = fieldnames(loaded);
        simscapeTrace = loaded.(fns{1});
    end
end
if isfield(simscapeTrace, 'trace')
    simscapeTrace = simscapeTrace.trace;
end
sim = struct('time', simscapeTrace.time(:), 'bodyPosition', simscapeTrace.bodyPosition, ...
    'bodyEuler', simscapeTrace.bodyEuler, 'jointPosition', simscapeTrace.jointPosition);

% --- common duration window ----------------------------------------------------
tEnd = min(min(isaac.time(end), sim.time(end)), options.duration);
isaacSel = isaac.time <= tEnd + 1e-9;
isaac.time = isaac.time(isaacSel);
isaac.bodyPosition = isaac.bodyPosition(isaacSel, :);
isaac.bodyEuler = isaac.bodyEuler(isaacSel, :);
isaac.jointPosition = isaac.jointPosition(isaacSel, :);

report = compareSimToSimResponse(isaac, sim);
report.isaacTracePath = isaacTracePath;
report.meta = struct();
if isfield(raw, 'meta')
    report.meta = raw.meta;
end

if ~options.writeEvidence
    return;
end

% --- evidence files ------------------------------------------------------------
reportPath = fullfile(outputDir, [options.tag '_comparison.json']);
fid = fopen(reportPath, 'w');
assert(fid > 0, 'cannot open report path');
fprintf(fid, '%s', jsonencode(report, PrettyPrint=true));
fclose(fid);

% The variable-step solver produces hundreds of thousands of samples, so
% the committable trace evidence is resampled onto a uniform 1 kHz grid.
% The comparison itself above uses the full-resolution data.
tUniform = (sim.time(1):0.001:sim.time(end)).';
simTraceOut = struct('time', tUniform, ...
    'bodyPosition', interp1(sim.time, sim.bodyPosition, tUniform, 'linear'), ...
    'bodyEuler', interp1(sim.time, sim.bodyEuler, tUniform, 'linear'), ...
    'jointPosition', interp1(sim.time, sim.jointPosition, tUniform, 'linear'));
simTraceOut.sampleRateHz = 1000;
fid = fopen(fullfile(outputDir, [options.tag '_simscape_trace.json']), 'w');
fprintf(fid, '%s', jsonencode(simTraceOut));
fclose(fid);

% markdown summary
mdPath = fullfile(outputDir, [options.tag '_comparison.md']);
fid = fopen(mdPath, 'w');
fprintf(fid, '# Stage 2 sim-to-sim 応答差記録(issue #52)\n\n');
fprintf(fid, 'Isaac Lab と Simscape MIL で同一ポリシー・同一初期状態の立位応答を比較した記録。\n\n');
fprintf(fid, '| 項目 | 値 |\n|---|---|\n');
fprintf(fid, '| 比較時間 | %.2f s(%d サンプル)|\n', report.timeDuration, report.sampleCount);
fprintf(fid, '| 位置 RMS 誤差 [m] | [%.4f %.4f %.4f](許容 %.3f)|\n', ...
    report.position.rmsError, report.tolerances.positionToleranceRms);
fprintf(fid, '| 位置最大誤差 [m] | [%.4f %.4f %.4f] |\n', report.position.maxError);
fprintf(fid, '| 姿勢 RMS 誤差 [deg] | [%.2f %.2f %.2f](許容 %.1f)|\n', ...
    report.attitude.rmsErrorDeg, report.tolerances.attitudeToleranceRmsDeg);
fprintf(fid, '| 姿勢最大誤差 [deg] | [%.2f %.2f %.2f] |\n', report.attitude.maxErrorDeg);
fprintf(fid, '| 関節平均 RMS 誤差 [deg] | %.2f(許容 %.1f)|\n', ...
    report.joint.meanRmsDeg, report.tolerances.jointToleranceRmsDeg);
fprintf(fid, '| 関節最大 RMS 誤差 [deg] | %.2f |\n', max(report.joint.rmsErrorDeg));
if report.diverged
    fprintf(fid, '| 発散時間 | %.3f s で位置差 5 cm 超過 |\n', report.divergenceTime);
else
    fprintf(fid, '| 発散時間 | なし(位置差 5 cm 未満) |\n');
end
fprintf(fid, '| 総合判定 | %s |\n\n', string(report.pass.overall));
fprintf(fid, '## 次段階の学習への反映\n\n');
fprintf(fid, '%s\n', feedbackText(report));
fclose(fid);

% comparison figure
fig = figure('Visible', 'off', 'Position', [100 100 1100 780]);
tiledlayout(3, 2, 'Padding', 'compact');
tIsa = isaac.time;
simT = sim.time;
nexttile; hold on;
for c = 1:3
    plot(tIsa, isaac.bodyPosition(:, c), '-', 'LineWidth', 1.2);
    plot(simT, sim.bodyPosition(:, c), '--', 'LineWidth', 1.0);
end
title('body position (solid Isaac / dashed Simscape)'); ylabel('m'); grid on;
legend('x I','x S','y I','y S','z I','z S', 'Location', 'best');
nexttile; hold on;
plot(tIsa, rad2deg(isaac.bodyEuler(:, 1:2)), '-', 'LineWidth', 1.2);
plot(simT, rad2deg(sim.bodyEuler(:, 1:2)), '--', 'LineWidth', 1.0);
title('roll/pitch'); ylabel('deg'); grid on;
legend('roll I','pitch I','roll S','pitch S', 'Location', 'best');
nexttile; hold on;
for c = [2, 3]
    plot(tIsa, rad2deg(isaac.jointPosition(:, c)), '-', 'LineWidth', 1.2);
    plot(simT, rad2deg(sim.jointPosition(:, c)), '--', 'LineWidth', 1.0);
end
title('FL hip pitch / knee absolute'); ylabel('deg'); grid on;
legend('pitch I','pitch S','knee I','knee S', 'Location', 'best');
nexttile; hold on;
posDiff = interp1(simT, sim.bodyPosition, tIsa, 'linear', 'extrap') - isaac.bodyPosition;
plot(tIsa, vecnorm(posDiff, 2, 2), 'LineWidth', 1.2);
title('position difference norm'); ylabel('m'); grid on;
nexttile; hold on;
jointDiff = interp1(simT, sim.jointPosition, tIsa, 'linear', 'extrap') - isaac.jointPosition;
plot(tIsa, rad2deg(rms(jointDiff, 2)), 'LineWidth', 1.2);
title('joint RMS difference'); ylabel('deg'); xlabel('time s'); grid on;
nexttile; hold on;
eulerDiff = interp1(simT, sim.bodyEuler, tIsa, 'linear', 'extrap') - isaac.bodyEuler;
plot(tIsa, rad2deg(eulerDiff), 'LineWidth', 1.2);
title('attitude difference'); ylabel('deg'); xlabel('time s'); grid on;
legend('roll','pitch','yaw', 'Location', 'best');
pngPath = fullfile(outputDir, [options.tag '_comparison.png']);
exportgraphics(fig, pngPath, 'Resolution', 150);
close(fig);

fprintf('%s\n', report.summaryText);
fprintf('sim-to-sim evidence written to %s\n', outputDir);
end

function text = feedbackText(report)
lines = strings(0);
if report.pass.overall
    lines(end+1) = "応答差は許容範囲内であり、現行のドメインランダム化範囲で Simscape MIL への移行を進められる。";
else
    if ~report.pass.position
        lines(end+1) = sprintf("位置応答差(RMS 最大 %.3f m)が許容を超える。接触パラメータ差と初期平衡の差が主因候補であり、次期学習では高さ方向の初期状態ばらつきを広げる。", max(report.position.rmsError));
    end
    if ~report.pass.attitude
        tol = report.tolerances.attitudeToleranceRmsDeg;
        if any(report.attitude.rmsErrorDeg(1:2) >= tol)
            lines(end+1) = sprintf("roll/pitch 応答差(RMS 最大 %.2f deg)が許容を超える。IMU ノイズ・バイアスのランダム化を次期学習へ追加する候補。", max(report.attitude.rmsErrorDeg(1:2)));
        end
        if report.attitude.rmsErrorDeg(3) >= tol
            lines(end+1) = sprintf("yaw 応答差(RMS %.2f deg)が許容を超える。ポリシーの観測に yaw は含まれず、方位は制御対象外のまま接触とアクチュエータの応答で決まる。次期学習では方位(または方位偏差)の観測と報酬の追加、および両シミュレータの摩擦係数・アクチュエータ更新周期の整合を候補とする。", report.attitude.rmsErrorDeg(3));
        end
    end
    if ~report.pass.joint
        lines(end+1) = sprintf("関節応答差(平均 RMS %.2f deg)が許容を超える。アクチュエータ摩擦スケールと遅延のランダム化を強化する候補。", report.joint.meanRmsDeg);
    end
end
text = strjoin(lines, sprintf('\n\n'));
end

function v = asMatrixColumn(x)
if iscell(x)
    x = cell2mat(x);
end
v = x(:);
end

function m = asNumericRows(x, width, nRows)
%ASNUMERICROWS Tolerate jsondecode returning either numeric matrices or
%cell arrays of row vectors for a JSON array-of-arrays.
if isnumeric(x)
    m = x;
else
    rows = cell(nRows, 1);
    for k = 1:nRows
        row = x{k};
        if iscell(row)
            row = cell2mat(row);
        end
        rows{k} = row(:).';
    end
    m = vertcat(rows{:});
end
if size(m, 2) ~= width && size(m, 1) == width
    m = m.';
end
end
