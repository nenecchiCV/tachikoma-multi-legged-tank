function analysis = runTachikomaDrivingCharacteristicMap(outputDir, options)
%RUNTACHIKOMADRIVINGCHARACTERISTICMAP Generate Stage-1 driving map artifacts.
%   The map scans leg length, front/rear longitudinal foot placement, and
%   outward hip-roll angle. Quantities are quasi-static design values for
%   flat ground. The saturated point-contact turn-resistance moment is a
%   conservative upper bound used for shape comparison; it is not a calibrated
%   tire/terrain model and must not be interpreted as a measured loss.

arguments
    outputDir string = ""
    options.verticalLegLengths (1, :) double = [0.24, 0.28, 0.31, 0.35]
    options.frontForwardOffsets (1, :) double = [-0.08, -0.04, 0.0, 0.04]
    options.rearBackwardOffsets (1, :) double = [-0.04, 0.0, 0.04, 0.08, 0.12, 0.16]
    options.outwardRollDegs (1, :) double = [0.0, 10.0, 20.0, 30.0]
end

rootDir = resolve_tachikoma_matlab_ws();
if outputDir == ""
    outputDir = string(fullfile(fileparts(rootDir), 'output', 'validation'));
end
if ~isfolder(outputDir)
    mkdir(outputDir);
end

rows = struct('verticalLegLength', {}, 'frontForwardOffset', {}, ...
    'rearBackwardOffset', {}, 'outwardRollDeg', {}, 'kinematicallyFeasible', {}, ...
    'wheelbaseM', {}, 'trackM', {}, 'bodyHeightM', {}, 'comHeightM', {}, ...
    'comXM', {}, 'yawInertiaKgM2', {}, 'frontNormalShare', {}, ...
    'turnResistanceMomentNm', {}, 'availableYawMomentNm', {}, ...
    'steerabilityRatio', {}, 'steerabilityMargin', {}, ...
    'conservativeSpotTurnFeasible', {}, 'yawAccelerationAuthorityRadS2', {}, ...
    'lateralAccelerationLimitMps2', {}, 'minTurnRadius0p5M', {}, ...
    'minTurnRadius1p0M', {}, 'minTurnRadius2p0M', {}, ...
    'rolloverRadius2p0M', {}, 'wheelSpeedRadius2p0M', {});
rowIndex = 0;
metricsCell = {};
for id = 1:numel(options.verticalLegLengths)
    d = options.verticalLegLengths(id);
    for ix = 1:numel(options.frontForwardOffsets)
        xf = options.frontForwardOffsets(ix);
        for ir = 1:numel(options.rearBackwardOffsets)
            xr = options.rearBackwardOffsets(ir);
            for ip = 1:numel(options.outwardRollDegs)
                rollDeg = options.outwardRollDegs(ip);
                shape = computeTachikomaVehicleShape(d, xf, xr, rollDeg);
                metrics = evaluateTachikomaSkidSteerShape(shape);
                rowIndex = rowIndex + 1;
                rows(rowIndex).verticalLegLength = d;
                rows(rowIndex).frontForwardOffset = xf;
                rows(rowIndex).rearBackwardOffset = xr;
                rows(rowIndex).outwardRollDeg = rollDeg;
                rows(rowIndex).kinematicallyFeasible = shape.kinematicallyFeasible;
                rows(rowIndex).wheelbaseM = shape.wheelbase;
                rows(rowIndex).trackM = shape.track;
                rows(rowIndex).bodyHeightM = shape.bodyHeight;
                rows(rowIndex).comHeightM = shape.comHeight;
                rows(rowIndex).comXM = shape.comXY(1);
                rows(rowIndex).yawInertiaKgM2 = shape.yawInertia;
                rows(rowIndex).frontNormalShare = shape.frontNormalShare;
                rows(rowIndex).turnResistanceMomentNm = metrics.turnResistanceMoment;
                rows(rowIndex).availableYawMomentNm = metrics.availableYawMoment;
                rows(rowIndex).steerabilityRatio = metrics.steerabilityRatio;
                rows(rowIndex).steerabilityMargin = metrics.steerabilityMargin;
                rows(rowIndex).conservativeSpotTurnFeasible = metrics.conservativeSpotTurnFeasible;
                rows(rowIndex).yawAccelerationAuthorityRadS2 = metrics.yawAccelerationAuthority;
                rows(rowIndex).lateralAccelerationLimitMps2 = metrics.lateralAccelerationLimit;
                rows(rowIndex).minTurnRadius0p5M = metrics.speedMetrics(1).minimumTurnRadius;
                rows(rowIndex).minTurnRadius1p0M = metrics.speedMetrics(2).minimumTurnRadius;
                rows(rowIndex).minTurnRadius2p0M = metrics.speedMetrics(4).minimumTurnRadius;
                rows(rowIndex).rolloverRadius2p0M = metrics.speedMetrics(4).rolloverRadius;
                rows(rowIndex).wheelSpeedRadius2p0M = metrics.speedMetrics(4).wheelSpeedRadius;
                metricsCell{rowIndex} = metrics; %#ok<AGROW>
            end
        end
    end
end

mapTable = struct2table(rows);
csvPath = fullfile(outputDir, 'stage1_driving_characteristic_map.csv');
writetable(mapTable, csvPath);

scheduleRows = struct('speedMps', {}, 'yawRateRadS', {}, ...
    'verticalLegLengthM', {}, 'frontForwardOffsetM', {}, 'rearBackwardOffsetM', {}, ...
    'outwardRollDeg', {}, 'driveHeightM', {}, 'driveFootOffsetFrontM', {}, ...
    'driveFootOffsetRearM', {}, 'wheelbaseM', {}, 'trackM', {}, 'comHeightM', {}, ...
    'steerabilityRatio', {}, 'conservativeSpotTurnFeasible', {}, ...
    'lateralAccelerationLimitMps2', {});
scheduleIndex = 0;
scheduleTargets = cell(18, 1);
for speed = [0.0, 0.5, 0.8, 1.2, 1.5, 2.0]
    for yawRate = [0.0, 0.75, 1.5]
        target = tachikomaDrivingShapeSchedule(speed, yawRate);
        scheduleIndex = scheduleIndex + 1;
        scheduleRows(scheduleIndex).speedMps = speed;
        scheduleRows(scheduleIndex).yawRateRadS = yawRate;
        scheduleRows(scheduleIndex).verticalLegLengthM = target.verticalLegLength;
        scheduleRows(scheduleIndex).frontForwardOffsetM = target.frontForwardOffset;
        scheduleRows(scheduleIndex).rearBackwardOffsetM = target.rearBackwardOffset;
        scheduleRows(scheduleIndex).outwardRollDeg = target.outwardRollDeg;
        scheduleRows(scheduleIndex).driveHeightM = target.driveHeight;
        scheduleRows(scheduleIndex).driveFootOffsetFrontM = target.driveFootOffsetFront;
        scheduleRows(scheduleIndex).driveFootOffsetRearM = target.driveFootOffsetRear;
        scheduleRows(scheduleIndex).wheelbaseM = target.wheelbase;
        scheduleRows(scheduleIndex).trackM = target.track;
        scheduleRows(scheduleIndex).comHeightM = target.comHeight;
        scheduleRows(scheduleIndex).steerabilityRatio = target.steerabilityRatio;
        scheduleRows(scheduleIndex).conservativeSpotTurnFeasible = target.conservativeSpotTurnFeasible;
        scheduleRows(scheduleIndex).lateralAccelerationLimitMps2 = target.lateralAccelerationLimit;
        scheduleTargets{scheduleIndex} = target;
    end
end
scheduleTable = struct2table(scheduleRows);
scheduleCsvPath = fullfile(outputDir, 'stage1_driving_shape_schedule.csv');
writetable(scheduleTable, scheduleCsvPath);

nominalShape = computeTachikomaVehicleShape(0.31, 0.0, 0.0, 0.0);
nominal = evaluateTachikomaSkidSteerShape(nominalShape);
wideShape = computeTachikomaVehicleShape(0.31, 0.0, 0.0, 20.0);
wide = evaluateTachikomaSkidSteerShape(wideShape);
compactTarget = tachikomaDrivingShapeSchedule(0.0, 1.5);
cruiseTarget = tachikomaDrivingShapeSchedule(2.0, 0.0);

matPath = fullfile(outputDir, 'stage1_driving_characteristic_map.mat');
mdPath = fullfile(outputDir, 'stage1_driving_characteristic_map.md');
analysis = struct();
analysis.table = mapTable;
analysis.metrics = metricsCell;
analysis.scheduleTable = scheduleTable;
analysis.scheduleTargets = scheduleTargets;
analysis.nominal = nominal;
analysis.wide20 = wide;
analysis.compactTarget = compactTarget;
analysis.cruiseTarget = cruiseTarget;
analysis.parameters = options;
save(matPath, 'analysis');

lines = strings(0, 1);
lines(end + 1) = "# Stage 1 走行車両特性マップ";
lines(end + 1) = "";
lines(end + 1) = sprintf('- 走査: 脚矢状面長 %d 値・前脚オフセット %d 値・後脚オフセット %d 値・股ロール %d 値、計 %d 形状。運動学的に成立する形状は %d 形状。', ...
    numel(options.verticalLegLengths), numel(options.frontForwardOffsets), ...
    numel(options.rearBackwardOffsets), numel(options.outwardRollDegs), ...
    height(mapTable), nnz(mapTable.kinematicallyFeasible));
lines(end + 1) = sprintf('- 公称形状（D=0.31 m, offsets=0, roll=0）: ホイールベース %.3f m、輪距 %.3f m、重心高 %.3f m、旋回抵抗上限 %.2f N m、利用ヨーモーメント %.2f N m、保守的 steerability %.2f。', ...
    nominal.wheelbase, nominal.track, nominal.comHeight, ...
    nominal.turnResistanceMoment, nominal.availableYawMoment, nominal.steerabilityRatio);
lines(end + 1) = sprintf('- 同じ脚長で外向き股ロール 20 deg とすると、輪距は %.3f m、横転限界横加速度は %.2f m/s^2、steerability は %.2f になる。股ロール幅拡大がスキッド低減に有効である。', ...
    wide.track, wide.lateralAccelerationLimit, wide.steerabilityRatio);
lines(end + 1) = sprintf('- 低速旋回形状 schedule(0 m/s, 1.5 rad/s): L %.3f m / W %.3f m / H %.3f m、steerability %.2f。', ...
    compactTarget.wheelbase, compactTarget.track, compactTarget.bodyHeight, compactTarget.steerabilityRatio);
lines(end + 1) = sprintf('- 高速直進形状 schedule(2 m/s, 0 rad/s): L %.3f m / W %.3f m / H %.3f m、横転限界横加速度 %.2f m/s^2、2 m/s の安定性下限旋回半径 %.2f m。', ...
    cruiseTarget.wheelbase, cruiseTarget.track, cruiseTarget.bodyHeight, ...
    cruiseTarget.lateralAccelerationLimit, cruiseTarget.characteristics.speedMetrics(4).minimumTurnRadius);
lines(end + 1) = "";
lines(end + 1) = "旋回抵抗モーメントは点接触で横摩擦が全面飽和した保守的上限 `mu_d * sum(N_i*|x_i-x_com|)` である。実機では接触変形と半径依存のせん断応答により一般に小さくなるため、steerability は形状比較の保守指標であって絶対的な旋回可否ではない。最小旋回半径列は横転限界と車輪無負荷周速から求めた動的安定性の下限であり、低速スキッド成立性とは別指標として読む。";
lines(end + 1) = "";
lines(end + 1) = "完全な表: `stage1_driving_characteristic_map.csv`。形状スケジュール: `stage1_driving_shape_schedule.csv` と `tachikomaDrivingShapeSchedule.m`。";
writelines(lines, mdPath);

analysis.artifacts = struct('csv', csvPath, 'scheduleCsv', scheduleCsvPath, ...
    'mat', matPath, 'markdown', mdPath);
fprintf('driving characteristic artifacts: %s, %s, %s\n', csvPath, scheduleCsvPath, mdPath);
fprintf('nominal steerability %.2f, compact target L %.3f W %.3f, cruise target L %.3f W %.3f\n', ...
    nominal.steerabilityRatio, compactTarget.wheelbase, compactTarget.track, ...
    cruiseTarget.wheelbase, cruiseTarget.track);
end
