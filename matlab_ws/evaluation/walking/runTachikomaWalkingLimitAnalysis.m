function analysis = runTachikomaWalkingLimitAnalysis(outputDir, options)
%RUNTACHIKOMAWALKINGLIMITANALYSIS Generate Stage-1 walking limit artifacts.

arguments
    outputDir string = ""
    options.strideLength (1, 1) double = 0.06
    options.scanStep (1, 1) double = 0.001
    options.safetyMargin (1, 1) double = 0.01
end

rootDir = resolve_tachikoma_matlab_ws();
if outputDir == ""
    outputDir = string(fullfile(fileparts(rootDir), 'output', 'validation'));
end
if ~isfolder(outputDir)
    mkdir(outputDir);
end

bodyHeights = [0.32, 0.34, 0.37, 0.40];
postures = [0.0, 0.0; 5.0, 0.0; 0.0, 5.0; 5.0, 5.0];
footLifts = [0.02, 0.04];
rows = struct('bodyHeight', {}, 'rollDeg', {}, 'pitchDeg', {}, 'footLift', {}, ...
    'strideLength', {}, 'positiveReachM', {}, 'negativeReachM', {}, ...
    'symmetricReachM', {}, 'heightNoiseAmplitudeLimitM', {}, ...
    'blockHeightLimitM', {}, 'staticXPlusM', {}, 'staticXMinusM', {}, ...
    'staticYPlusM', {}, 'staticYMinusM', {}, 'staticApproxAreaM2', {}, ...
    'staticMinExtentM', {}, 'quasiStaticFeasible', {}, ...
    'ga3NoiseHeightLimitM', {}, 'ga3BlockHeightLimitM', {}, ...
    'turnMaxDegPerCycle', {}, 'turnRecommendedGateDeg', {});
rowIndex = 0;
regionCache = containers.Map('KeyType', 'char', 'ValueType', 'any');
turnCache = containers.Map('KeyType', 'char', 'ValueType', 'any');
for ih = 1:numel(bodyHeights)
    bodyHeight = bodyHeights(ih);
    turnKey = sprintf('turn_%.3f', bodyHeight);
    if ~isKey(turnCache, turnKey)
        turnCache(turnKey) = computeTachikomaTurnStepLimit(bodyHeight);
    end
    turnLimit = turnCache(turnKey);
    for ip = 1:size(postures, 1)
        rollDeg = postures(ip, 1);
        pitchDeg = postures(ip, 2);
        reach = computeTachikomaWalkingReach(bodyHeight, rollDeg, pitchDeg, ...
            options.strideLength, scanStep=options.scanStep);
        regionKey = sprintf('region_%.3f_%.1f_%.1f', bodyHeight, rollDeg, pitchDeg);
        if ~isKey(regionCache, regionKey)
            regionCache(regionKey) = computeTachikomaStaticFeasibleRegion( ...
                bodyHeight, rollDeg, pitchDeg, maxOffset=0.30, offsetStep=0.01);
        end
        region = regionCache(regionKey);
        for il = 1:numel(footLifts)
            footLift = footLifts(il);
            symmetricReach = min(reach.positiveReach, reach.negativeReach);
            noiseLimit = max(0.0, symmetricReach - 0.5 * footLift - options.safetyMargin);
            blockLimit = max(0.0, reach.positiveReach - footLift - options.safetyMargin);
            staticMinExtent = min([region.xPlus, region.xMinus, region.yPlus, region.yMinus]);
            quasiStaticFeasible = region.centerFeasible && staticMinExtent >= 0.03 && ...
                turnLimit.maxAbsDeg >= 10.0;
            gaitNoiseLimit = noiseLimit * double(quasiStaticFeasible);
            gaitBlockLimit = blockLimit * double(quasiStaticFeasible);
            rowIndex = rowIndex + 1;
            rows(rowIndex).bodyHeight = bodyHeight;
            rows(rowIndex).rollDeg = rollDeg;
            rows(rowIndex).pitchDeg = pitchDeg;
            rows(rowIndex).footLift = footLift;
            rows(rowIndex).strideLength = options.strideLength;
            rows(rowIndex).positiveReachM = reach.positiveReach;
            rows(rowIndex).negativeReachM = reach.negativeReach;
            rows(rowIndex).symmetricReachM = symmetricReach;
            rows(rowIndex).heightNoiseAmplitudeLimitM = noiseLimit;
            rows(rowIndex).blockHeightLimitM = blockLimit;
            rows(rowIndex).staticXPlusM = region.xPlus;
            rows(rowIndex).staticXMinusM = region.xMinus;
            rows(rowIndex).staticYPlusM = region.yPlus;
            rows(rowIndex).staticYMinusM = region.yMinus;
            rows(rowIndex).staticApproxAreaM2 = region.approximateArea;
            rows(rowIndex).staticMinExtentM = staticMinExtent;
            rows(rowIndex).quasiStaticFeasible = quasiStaticFeasible;
            rows(rowIndex).ga3NoiseHeightLimitM = gaitNoiseLimit;
            rows(rowIndex).ga3BlockHeightLimitM = gaitBlockLimit;
            rows(rowIndex).turnMaxDegPerCycle = turnLimit.maxAbsDeg;
            rows(rowIndex).turnRecommendedGateDeg = turnLimit.recommendedGateDeg;
        end
    end
end

limitTable = struct2table(rows);
csvPath = fullfile(outputDir, 'stage1_walking_height_limits.csv');
matPath = fullfile(outputDir, 'stage1_walking_limit_analysis.mat');
mdPath = fullfile(outputDir, 'stage1_walking_limit_analysis.md');
writetable(limitTable, csvPath);

baselineMask = limitTable.bodyHeight == 0.34 & limitTable.rollDeg == 0.0 & ...
    limitTable.pitchDeg == 0.0 & limitTable.footLift == 0.04;
baseline = limitTable(find(baselineMask, 1, 'first'), :);
turnNominal = computeTachikomaTurnStepLimit(0.34);
analysis = struct();
analysis.table = limitTable;
analysis.baseline = baseline;
analysis.turnNominal = turnNominal;
analysis.parameters = struct('strideLength', options.strideLength, ...
    'scanStep', options.scanStep, 'safetyMargin', options.safetyMargin, ...
    'bodyHeights', bodyHeights, 'postures', postures, 'footLifts', footLifts);
save(matPath, 'analysis');

lines = strings(0, 1);
lines(end + 1) = "# Stage 1 歩行高さ限界解析";
lines(end + 1) = "";
lines(end + 1) = sprintf('- 歩幅 reserve: %.3f m、安全余裕: %.3f m、走査刻み: %.3f m', ...
    options.strideLength, options.safetyMargin, options.scanStep);
lines(end + 1) = sprintf('- 公称体高 0.34 m・水平姿勢・足上げ 0.04 m: 高さ場振幅上限 %.3f m、ブロック高さ上限 %.3f m', ...
    baseline.heightNoiseAmplitudeLimitM, baseline.blockHeightLimitM);
lines(end + 1) = sprintf('- その場旋回の理論上限: 1 足配置更新周期あたり %.1f deg。推奨 GA ゲート: %.1f deg', ...
    turnNominal.maxAbsDeg, turnNominal.recommendedGateDeg);
lines(end + 1) = "";
lines(end + 1) = "凸方向 reach は適応足配置を許す運動学的上限であり、安定した歩行系列を証明するものではない。凹方向 reach は前脚前方・後脚後方の歩幅開きを reserve する。高さ場上限は `min(positive, negative) - 0.5*footLift - safetyMargin`、ブロック上限は `positiveReach - footLift - safetyMargin` とする。GA3 候補列は、トルク制約付き静的可行領域が中心で成立し、各軸方向へ 0.03 m 以上の余裕を持ち、1 周期 10 deg 以上の旋回ができる場合だけ非ゼロとする。";
lines(end + 1) = "";
lines(end + 1) = "完全な表: `stage1_walking_height_limits.csv`";
writelines(lines, mdPath);
analysis.artifacts = struct('csv', csvPath, 'mat', matPath, 'markdown', mdPath);
fprintf('walking limit artifacts: %s, %s, %s\n', csvPath, matPath, mdPath);
fprintf('nominal noise limit %.3f m block %.3f m turn %.1f deg\n', ...
    baseline.heightNoiseAmplitudeLimitM, baseline.blockHeightLimitM, turnNominal.maxAbsDeg);
end
