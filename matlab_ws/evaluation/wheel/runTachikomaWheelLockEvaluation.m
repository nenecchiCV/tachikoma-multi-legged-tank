function evaluation = runTachikomaWheelLockEvaluation(outputDir)
%RUNTACHIKOMAWHEELLOCKEVALUATION Generate Stage-1 wheel-lock evidence artifacts.

if nargin < 1 || isempty(outputDir)
    rootDir = resolve_tachikoma_matlab_ws();
    outputDir = fullfile(fileparts(rootDir), 'output', 'validation');
end
if ~isfolder(outputDir)
    mkdir(outputDir);
end

evaluation = evaluateTachikomaWheelLockFeasibility();
caseRows = repmat(struct('caseName', "", 'rollingForceN', 0.0, 'torqueDemandNm', 0.0, ...
    'torqueDemandWithCoulombAssistNm', 0.0, 'continuousTorqueMarginNm', 0.0, ...
    'maxAbsDriftM', 0.0, 'finalAbsDriftM', 0.0, 'driftLimitM', 0.0, ...
    'driftPass', false, 'steadyTorqueNm', 0.0, 'maxAbsTorqueNm', 0.0, ...
    'continuousTorquePass', false, 'steadyCurrentEstimateA', 0.0, ...
    'steadyCopperPowerEstimateW', 0.0, 'steadyCopperPowerMinW', 0.0, ...
    'steadyCopperPowerMaxW', 0.0, 'heatEnergy60sJ', 0.0), numel(evaluation.cases), 1);
for k = 1:numel(evaluation.cases)
    c = evaluation.cases(k);
    caseRows(k).caseName = c.name;
    caseRows(k).rollingForceN = c.rollingForce;
    caseRows(k).torqueDemandNm = c.torqueDemand;
    caseRows(k).torqueDemandWithCoulombAssistNm = c.torqueDemandWithCoulombAssist;
    caseRows(k).continuousTorqueMarginNm = c.continuousTorqueMargin;
    caseRows(k).maxAbsDriftM = c.maxAbsDrift;
    caseRows(k).finalAbsDriftM = c.finalAbsDrift;
    caseRows(k).driftLimitM = c.driftLimit;
    caseRows(k).driftPass = c.driftPass;
    caseRows(k).steadyTorqueNm = c.steadyTorque;
    caseRows(k).maxAbsTorqueNm = c.maxAbsTorque;
    caseRows(k).continuousTorquePass = c.continuousTorquePass;
    caseRows(k).steadyCurrentEstimateA = c.steadyCurrentEstimate;
    caseRows(k).steadyCopperPowerEstimateW = c.steadyCopperPowerEstimate;
    caseRows(k).steadyCopperPowerMinW = c.steadyCopperPowerRange(1);
    caseRows(k).steadyCopperPowerMaxW = c.steadyCopperPowerRange(2);
    caseRows(k).heatEnergy60sJ = c.heatEnergy60sEstimate;
end
caseTable = struct2table(caseRows);
postureTable = struct2table(evaluation.posture);

csvPath = fullfile(outputDir, 'stage1_wheel_lock_cases.csv');
postureCsvPath = fullfile(outputDir, 'stage1_wheel_lock_posture_matrix.csv');
matPath = fullfile(outputDir, 'stage1_wheel_lock_evaluation.mat');
mdPath = fullfile(outputDir, 'stage1_wheel_lock_evaluation.md');
writetable(caseTable, csvPath);
writetable(postureTable, postureCsvPath);
save(matPath, 'evaluation');

lock = evaluation.lock;
lines = strings(0, 1);
lines(end + 1) = "# Stage 1 車輪ロック成立性評価";
lines(end + 1) = "";
lines(end + 1) = sprintf('- 車輪アクチュエータ: Repeat Max 2006 + 27:1 hub、連続 %.2f N m、ピーク %.2f N m、Coulomb 摩擦 %.3f N m', ...
    lock.continuousTorque, lock.peakTorque, lock.coulombFriction);
lines(end + 1) = sprintf('- 転がり方向力換算: 連続 %.1f N/車輪、ピーク %.1f N/車輪。Coulomb 摩擦を保持助けとして数えると連続 %.1f N/車輪', ...
    lock.rollingContinuousForce, lock.rollingPeakForce, lock.rollingContinuousForceWithFriction);
lines(end + 1) = sprintf('- 4 接触の静的力分配は roll/pitch ±%.0f deg 全組合せで成立し、最小ノルム解の転がり方向力は 0 N。これに対し、±%.0f deg 姿勢の全接線重力成分 %.2f N を 1 車輪に集中させる保守条件でも、必要保持トルクは %.3f N m（連続定格比 %.1f %%）', ...
    evaluation.attitudeLimitDeg, ...
    evaluation.attitudeLimitDeg, evaluation.totalTangentialForceAtLimit, ...
    evaluation.totalTangentialForceAtLimit * lock.wheelRadius, ...
    100.0 * evaluation.totalTangentialForceAtLimit * lock.wheelRadius / lock.continuousTorque);
lines(end + 1) = sprintf('- 最大ドリフト: 等分配 %.4f m、1 車輪集中 %.4f m、QP 連続境界 %.4f m。平地目標 %.3f m、傾斜目標 %.3f m', ...
    evaluation.cases(1).maxAbsDrift, evaluation.cases(2).maxAbsDrift, ...
    evaluation.cases(3).maxAbsDrift, evaluation.cases(1).driftLimit, evaluation.cases(3).driftLimit);
lines(end + 1) = sprintf('- 1 車輪集中時の定常電気加熱推定: %.2f W（抵抗感度 %.2f〜%.2f W）、60 s で %.1f J', ...
    evaluation.cases(2).steadyCopperPowerEstimate, evaluation.cases(2).steadyCopperPowerRange(1), ...
    evaluation.cases(2).steadyCopperPowerRange(2), evaluation.cases(2).heatEnergy60sEstimate);
lines(end + 1) = sprintf('- 機械式ブレーキ判定: %s', evaluation.brakeDecision);
lines(end + 1) = "";
lines(end + 1) = "## 結果表";
lines(end + 1) = "";
lines(end + 1) = "| case | force [N] | torque [N m] | max drift [m] | steady torque [N m] | heat [W] | pass |";
lines(end + 1) = "|---|---:|---:|---:|---:|---:|---|";
caseLines = strings(height(caseTable), 1);
for k = 1:height(caseTable)
    passText = "pass";
    if ~caseTable.driftPass(k) || ~caseTable.continuousTorquePass(k)
        passText = "fail";
    end
    caseLines(k) = sprintf('| %s | %.2f | %.3f | %.4f | %.3f | %.2f | %s |', ...
        caseTable.caseName(k), caseTable.rollingForceN(k), caseTable.torqueDemandNm(k), ...
        caseTable.maxAbsDriftM(k), caseTable.steadyTorqueNm(k), ...
        caseTable.steadyCopperPowerEstimateW(k), passText);
end
lines(end + (1:numel(caseLines))) = caseLines;
lines(end + 1) = "";
lines(end + 1) = "## 解釈上の注意";
lines(end + 1) = "";
lines(end + 1) = "理想化した水平姿勢では全接線力をゼロに分配できる。本評価はその最小解に依存せず、±10 deg 姿勢・荷重移動・力配分誤差を覆う保守境界として、全車輪分の接線重力成分を 1 車輪に集中させる。動的モデルは独立車輪の境界モデルであり、出力側アクチュエータ遅れ、トルク飽和、PI/PD 位置保持、Coulomb/粘性摩擦を含む。Coulomb 摩擦は動的シミュレーションでは運動を妨げる損失として扱い、保持助けは別列で上限評価する。";
lines(end + 1) = "";
lines(end + 1) = "巻線抵抗と熱抵抗は公開値ではないため、温度ではなく銅損感度として評価する。連続トルク定格内にあることが熱成立性の主根拠であり、表中の銅損は ESC/巻線設計へ渡す一次見積もりである。ブレーキ判定は通電位置保持に限る。無給電パーキングを要求する場合は本結果だけでは否定できず、質量 0.060 kg のブレーキ案を安全機構として別途検討する。";
lines(end + 1) = "";
lines(end + 1) = "完全な表: `stage1_wheel_lock_cases.csv`、姿勢行列: `stage1_wheel_lock_posture_matrix.csv`";
writelines(lines, mdPath);

evaluation.artifacts = struct('csv', csvPath, 'postureCsv', postureCsvPath, ...
    'mat', matPath, 'markdown', mdPath);
fprintf('wheel lock artifacts: %s, %s, %s, %s\n', csvPath, postureCsvPath, matPath, mdPath);
fprintf('wheel lock passed %d, concentrated drift %.4f m torque %.3f N m\n', ...
    evaluation.passed, evaluation.cases(2).maxAbsDrift, evaluation.cases(2).torqueDemand);
end
