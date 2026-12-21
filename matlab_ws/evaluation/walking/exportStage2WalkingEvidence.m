function evidence = exportStage2WalkingEvidence(outputDir)
%EXPORTSTAGE2WALKINGEVIDENCE Generate the committable Stage-2 bench evidence.
%   Runs the walking estimator, contact fusion, stance force allocation, and
%   gait planner benches and writes CSV/MD/PNG artifacts to output/validation.
%   These are the acceptance records for issues #49 (estimation accuracy,
%   contact latency, false positives), #50 (foothold/CoM margins on flat,
%   heightfield, and block terrain), and #51 (pose-step tracking and force
%   constraint satisfaction).

arguments
    outputDir (1, :) char = fullfile(fileparts(fileparts(fileparts(fileparts(mfilename('fullpath'))))), 'output', 'validation')
end

if ~isfolder(outputDir)
    mkdir(outputDir);
end

evidence = struct();
evidence.generated = char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss'));

% === #49 estimator accuracy bench ==============================================
[errPos, errVel, errEuler] = simulateWalkingEstimatorBench('noise', true, 'oscillation', true);
ss = 1001:size(errPos, 1);
estMetrics = struct();
estMetrics.posRmsX = rms(errPos(ss, 1));
estMetrics.posRmsY = rms(errPos(ss, 2));
estMetrics.posRmsZ = rms(errPos(ss, 3));
estMetrics.velRmsX = rms(errVel(ss, 1));
estMetrics.velRmsY = rms(errVel(ss, 2));
estMetrics.rollRmsDeg = rms(errEuler(ss, 1));
estMetrics.pitchRmsDeg = rms(errEuler(ss, 2));
estMetrics.yawRmsDeg = rms(errEuler(ss, 3));
estMetrics.rollMaxDeg = max(abs(errEuler(ss, 1)));

[errPosNF, ~, errEulerNF] = simulateWalkingEstimatorBench('noise', false, 'oscillation', false);
ssNF = 1001:size(errPosNF, 1);
estMetrics.posRmsXNoiseFree = rms(errPosNF(ssNF, 1));
estMetrics.posRmsZNoiseFree = rms(errPosNF(ssNF, 3));
estMetrics.rollRmsDegNoiseFree = rms(errEulerNF(ssNF, 1));
evidence.estimator = estMetrics;

% === #49 contact fusion bench ==================================================
[latency, falsePositives, accuracy] = simulateWalkingContactBench();
contactMetrics = struct('latencyMeanMs', latency.mean, 'latencyMaxMs', latency.max, ...
    'latencyCount', latency.count, 'falsePositives', falsePositives, 'accuracy', accuracy);
evidence.contact = contactMetrics;

estRows = {
    'posRmsX_m', estMetrics.posRmsX, 0.005, estMetrics.posRmsX < 0.005;
    'posRmsY_m', estMetrics.posRmsY, 0.005, estMetrics.posRmsY < 0.005;
    'posRmsZ_m', estMetrics.posRmsZ, 0.003, estMetrics.posRmsZ < 0.003;
    'velRmsX_mps', estMetrics.velRmsX, 0.015, estMetrics.velRmsX < 0.015;
    'velRmsY_mps', estMetrics.velRmsY, 0.015, estMetrics.velRmsY < 0.015;
    'rollRms_deg', estMetrics.rollRmsDeg, 1.0, estMetrics.rollRmsDeg < 1.0;
    'pitchRms_deg', estMetrics.pitchRmsDeg, 0.5, estMetrics.pitchRmsDeg < 0.5;
    'yawRms_deg', estMetrics.yawRmsDeg, 0.5, estMetrics.yawRmsDeg < 0.5;
    'posRmsX_noiseFree_m', estMetrics.posRmsXNoiseFree, 0.001, estMetrics.posRmsXNoiseFree < 0.001;
    'rollRms_noiseFree_deg', estMetrics.rollRmsDegNoiseFree, 0.2, estMetrics.rollRmsDegNoiseFree < 0.2;
    'contactLatencyMean_ms', contactMetrics.latencyMeanMs, 15.0, contactMetrics.latencyMeanMs < 15.0;
    'contactLatencyMax_ms', contactMetrics.latencyMaxMs, 30.0, contactMetrics.latencyMaxMs < 30.0;
    'contactFalsePositives', contactMetrics.falsePositives, 0.0, contactMetrics.falsePositives == 0;
    'contactAccuracy', contactMetrics.accuracy, 0.90, contactMetrics.accuracy > 0.90};
writeMetricCsv(fullfile(outputDir, 'stage2_walking_estimator_bench.csv'), estRows);

% === #51 stance bench: pose step ===============================================
step = struct('height', 0.36, 'roll', deg2rad(3.0), 'pitch', deg2rad(-2.0));
[benchLog, finalState] = simulateWalkingStanceBench('duration', 4.0, 'poseStep', step);
stanceMetrics = struct();
stanceMetrics.heightSsError = abs(finalState.position(3) - 0.36);
stanceMetrics.rollSsErrorDeg = abs(rad2deg(finalState.euler(1)) - 3.0);
stanceMetrics.pitchSsErrorDeg = abs(rad2deg(finalState.euler(2)) + 2.0);
postStep = benchLog.time >= 0.5;
stanceMetrics.heightOvershoot = max(benchLog.position(postStep, 3)) - 0.36;
stanceMetrics.maxRollingForce = max(benchLog.maxRollingForce);
stanceMetrics.minNormalForce = min(benchLog.minNormalForce);
stanceMetrics.maxFrictionRatio = max(benchLog.maxFrictionRatio);
stanceMetrics.maxTorque = max(benchLog.maxTorque);
% settling time: first time after which height stays within +/-5 mm of target
settleTol = 0.005;
inside = abs(benchLog.position(:, 3) - 0.36) < settleTol & benchLog.time >= 0.5;
settleTime = inf;
for k = 1:numel(benchLog.time)
    if benchLog.time(k) >= 0.5 && all(inside(k:end))
        settleTime = benchLog.time(k) - 0.5;
        break;
    end
end
stanceMetrics.heightSettlingTime = settleTime;

% QP allocation timing (100 warm-started calls)
contacts = [0.18, 0.13, 0.0; 0.18, -0.13, 0.0; -0.18, 0.13, 0.0; -0.18, -0.13, 0.0];
wrench = [0.0; 0.0; 7.92 * 9.81; 0.0; 0.0; 0.0];
activeSet = [];
tic;
for k = 1:100
    [~, infoQp] = allocateWalkingStanceForces(contacts, wrench, [0.0; 0.0; 0.34], 0.0, 'activeSetIn', activeSet);
    activeSet = infoQp.activeSetOut;
end
stanceMetrics.qpTimePerCallMs = 1e3 * toc / 100;
evidence.stance = stanceMetrics;

stanceRows = {
    'heightSsError_m', stanceMetrics.heightSsError, 0.01, stanceMetrics.heightSsError < 0.01;
    'rollSsError_deg', stanceMetrics.rollSsErrorDeg, 1.0, stanceMetrics.rollSsErrorDeg < 1.0;
    'pitchSsError_deg', stanceMetrics.pitchSsErrorDeg, 1.0, stanceMetrics.pitchSsErrorDeg < 1.0;
    'heightOvershoot_m', stanceMetrics.heightOvershoot, 0.01, stanceMetrics.heightOvershoot < 0.01;
    'heightSettlingTime_s', stanceMetrics.heightSettlingTime, 2.0, stanceMetrics.heightSettlingTime < 2.0;
    'maxRollingForce_N', stanceMetrics.maxRollingForce, 20.0, stanceMetrics.maxRollingForce <= 20.0 + 1e-6;
    'minNormalForce_N', stanceMetrics.minNormalForce, 0.0, stanceMetrics.minNormalForce > 0.0;
    'qpTimePerCall_ms', stanceMetrics.qpTimePerCallMs, 2.0, stanceMetrics.qpTimePerCallMs < 2.0};
% --- swing touchdown accuracy bench -------------------------------------------
[~, swingNominal] = simulateWalkingSwingBench('scenario', 'nominal');
[~, swingEarly] = simulateWalkingSwingBench('scenario', 'earlyContact');
[~, swingLate] = simulateWalkingSwingBench('scenario', 'lateContact');
swingMetrics = struct('nominalErrorNorm', swingNominal.touchdownErrorNorm, ...
    'probeDepthMm', 1e3 * swingLate.maxProbeDepth);
evidence.swing = swingMetrics;
stanceRows(end+1, :) = {'swingTouchdownError_m', swingNominal.touchdownErrorNorm, 0.005, swingNominal.touchdownErrorNorm < 0.005};
stanceRows(end+1, :) = {'swingProbeDepth_m', swingLate.maxProbeDepth, 0.010, swingLate.maxProbeDepth > 0.010};
stanceRows(end+1, :) = {'swingEarlyContactInStance', double(swingEarly.swingEndedInStance), 1.0, swingEarly.swingEndedInStance};
writeMetricCsv(fullfile(outputDir, 'stage2_walking_stance_bench.csv'), stanceRows);

% === #50 planner artifacts =======================================================
planDir = fullfile(outputDir);
artifacts = generateWalkingPlanArtifacts(planDir, 'duration', 10.0);
% rename to the stage2 evidence prefix
caseNames = fieldnames(artifacts.cases);
planRows = cell(0, 4);
for k = 1:numel(caseNames)
    c = artifacts.cases.(caseNames{k});
    oldPng = char(fullfile(outputDir, sprintf('walking_plan_%s.png', c.label)));
    newPng = char(fullfile(outputDir, sprintf('stage2_walking_plan_%s.png', c.label)));
    if isfile(oldPng) && ~strcmp(oldPng, newPng)
        movefile(oldPng, newPng, 'f');
    end
    m = c.metrics;
    planRows(end+1, :) = {caseNames{k}, m.minSwingMargin, m.stepCount, m.averageForwardSpeed}; %#ok<AGROW>
end
evidence.planner = artifacts.cases;

fid = fopen(fullfile(outputDir, 'stage2_walking_plan_metrics.csv'), 'w');
fprintf(fid, 'case,minSwingMargin_m,stepCount,averageForwardSpeed_mps\n');
for k = 1:size(planRows, 1)
    fprintf(fid, '%s,%.6f,%d,%.4f\n', planRows{k, 1}, planRows{k, 2}, planRows{k, 3}, planRows{k, 4});
end
fclose(fid);
if isfile(fullfile(planDir, 'walking_plan_metrics.mat'))
    delete(fullfile(planDir, 'walking_plan_metrics.mat'));
end

% === markdown summary ============================================================
writeSummaryMd(outputDir, estMetrics, contactMetrics, stanceMetrics, planRows, swingNominal, swingEarly, swingLate);

fprintf('Stage-2 walking evidence written to %s\n', outputDir);
end

function writeMetricCsv(path, rows)
fid = fopen(path, 'w');
fprintf(fid, 'metric,value,limit,pass\n');
for k = 1:size(rows, 1)
    fprintf(fid, '%s,%.6g,%.6g,%d\n', rows{k, 1}, rows{k, 2}, rows{k, 3}, rows{k, 4});
end
fclose(fid);
end

function writeSummaryMd(outputDir, estMetrics, contactMetrics, stanceMetrics, planRows, swingNominal, swingEarly, swingLate)
fid = fopen(fullfile(outputDir, 'stage2_walking_bench_evidence.md'), 'w');
fprintf(fid, '# Stage 2 歩行構成要素ベンチ証跡(issue #49/#50/#51)\n\n');
fprintf(fid, '歩行構成要素の受入証跡。すべて `exportStage2WalkingEvidence` で再現可能。\n\n');

fprintf(fid, '## #49 歩行用推定器と接地判定\n\n');
fprintf(fid, 'crawl 0.10 m/s の合成センサベンチ(ノイズ・姿勢振動あり、定常部 1-3 s)。\n\n');
fprintf(fid, '| 指標 | 値 | 判定基準 | 結果 |\n|---|---|---|---|\n');
fprintf(fid, '| 位置 RMS 誤差 x/y/z | %.2f / %.2f / %.2f mm | < 5 / 5 / 3 mm | %s |\n', ...
    1e3 * estMetrics.posRmsX, 1e3 * estMetrics.posRmsY, 1e3 * estMetrics.posRmsZ, verdictText(estMetrics.posRmsX < 0.005 && estMetrics.posRmsY < 0.005 && estMetrics.posRmsZ < 0.003));
fprintf(fid, '| 速度 RMS 誤差 x/y | %.1f / %.1f mm/s | < 15 mm/s | %s |\n', ...
    1e3 * estMetrics.velRmsX, 1e3 * estMetrics.velRmsY, verdictText(max(estMetrics.velRmsX, estMetrics.velRmsY) < 0.015));
fprintf(fid, '| 姿勢 RMS 誤差 roll/pitch/yaw | %.3f / %.3f / %.3f deg | < 1.0 / 0.5 / 0.5 deg | %s |\n', ...
    estMetrics.rollRmsDeg, estMetrics.pitchRmsDeg, estMetrics.yawRmsDeg, verdictText(estMetrics.rollRmsDeg < 1.0 && max(estMetrics.pitchRmsDeg, estMetrics.yawRmsDeg) < 0.5));
fprintf(fid, '| 無ノイズ位置 RMS x/z | %.2f / %.2f mm | < 1 mm(構造正当性) | %s |\n', ...
    1e3 * estMetrics.posRmsXNoiseFree, 1e3 * estMetrics.posRmsZNoiseFree, verdictText(max(estMetrics.posRmsXNoiseFree, estMetrics.posRmsZNoiseFree) < 0.001));
fprintf(fid, '| 着地検出遅延 平均/最大 | %.1f / %.1f ms | < 15 / 30 ms | %s |\n', ...
    contactMetrics.latencyMeanMs, contactMetrics.latencyMaxMs, verdictText(contactMetrics.latencyMeanMs < 15.0 && contactMetrics.latencyMaxMs < 30.0));
fprintf(fid, '| 着地誤検出 | %d 件 | 0 件 | %s |\n', contactMetrics.falsePositives, verdictText(contactMetrics.falsePositives == 0));
fprintf(fid, '| 接地判定正確度 | %.2f %% | > 90 %% | %s |\n\n', 100 * contactMetrics.accuracy, verdictText(contactMetrics.accuracy > 0.90));

fprintf(fid, '## #51 立脚力配分 QP と遊脚制御\n\n');
fprintf(fid, '重心動力学ベンチでの指定姿勢ステップ(高さ 0.34-0.36 m・roll +3 deg・pitch -2 deg)。\n\n');
fprintf(fid, '| 指標 | 値 | 判定基準(GA1 系)| 結果 |\n|---|---|---|---|\n');
fprintf(fid, '| 高さ定常誤差 | %.2f mm | < 10 mm | %s |\n', 1e3 * stanceMetrics.heightSsError, verdictText(stanceMetrics.heightSsError < 0.01));
fprintf(fid, '| roll/pitch 定常誤差 | %.3f / %.3f deg | < 1.0 deg | %s |\n', ...
    stanceMetrics.rollSsErrorDeg, stanceMetrics.pitchSsErrorDeg, verdictText(max(stanceMetrics.rollSsErrorDeg, stanceMetrics.pitchSsErrorDeg) < 1.0));
fprintf(fid, '| 高さ整定時間 | %.3f s | < 2.0 s | %s |\n', stanceMetrics.heightSettlingTime, verdictText(stanceMetrics.heightSettlingTime < 2.0));
fprintf(fid, '| 高さオーバーシュート | %.2f mm | < 10 mm | %s |\n', 1e3 * stanceMetrics.heightOvershoot, verdictText(stanceMetrics.heightOvershoot < 0.01));
fprintf(fid, '| 転がり方向力の最大 | %.2f N | <= 20 N(車輪保持トルク上限)| %s |\n', stanceMetrics.maxRollingForce, verdictText(stanceMetrics.maxRollingForce <= 20.0 + 1e-6));
fprintf(fid, '| 最小法線力 | %.2f N | > 0 N(引張禁止)| %s |\n', stanceMetrics.minNormalForce, verdictText(stanceMetrics.minNormalForce > 0.0));
fprintf(fid, '| 最大摩擦比 | %.3f | < 0.7(摩擦錐)| %s |\n', stanceMetrics.maxFrictionRatio, verdictText(stanceMetrics.maxFrictionRatio < 0.7));
fprintf(fid, '| QP 計算時間(ウォームスタート)| %.3f ms/call | < 2 ms(500 Hz)| %s |\n', stanceMetrics.qpTimePerCallMs, verdictText(stanceMetrics.qpTimePerCallMs < 2.0));
fprintf(fid, '| 遊脚着地誤差(指令鎖ベンチ)| %.2f mm | < 5 mm | %s |\n', 1e3 * swingNominal.touchdownErrorNorm, verdictText(swingNominal.touchdownErrorNorm < 0.005));
fprintf(fid, '| 早期接地で立脚統合 | %d | 1(統合)| %s |\n', swingEarly.swingEndedInStance, verdictText(swingEarly.swingEndedInStance));
fprintf(fid, '| 遅延接地の探査下降 | %.1f mm | > 10 mm 下降後に接地 | %s |\n\n', 1e3 * swingLate.maxProbeDepth, verdictText(swingLate.maxProbeDepth > 0.010));
fprintf(fid, '遊脚ベンチは指令鎖(足場目標-ベジエ軌道-IK-FK)の単体検証であり、関節サーボの動的追従は MIL ハーネス側の検証範囲とする。\n\n');

fprintf(fid, '## #50 歩容生成・足場選択・crawl 重心軌道\n\n');
fprintf(fid, '10 s・vx 0.08 m/s の計画リプレイ。証跡図は `stage2_walking_plan_<case>.png`。\n\n');
fprintf(fid, '| 地形 | 最小スイング余裕 | 歩数 | 平均速度 | 判定 |\n|---|---|---|---|---|\n');
for k = 1:size(planRows, 1)
    fprintf(fid, '| %s | %+.2f mm | %d | %.3f m/s | %s |\n', ...
        planRows{k, 1}, 1e3 * planRows{k, 2}, planRows{k, 3}, planRows{k, 4}, verdictText(planRows{k, 2} > 0));
end
fprintf(fid, '\n余裕が正であることは、遊脚中も重心投影が支持多角形内に残る準静的 crawl の成立条件である。\n');
fclose(fid);
end

function text = verdictText(pass)
if pass
    text = '合格';
else
    text = '不合格';
end
end
