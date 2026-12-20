function metrics = evaluate_stage6_scenario_metrics(result, options)
%EVALUATE_STAGE6_SCENARIO_METRICS Extract common Stage-6 scenario evidence.
%   Metrics use evaluation-only truth after the simulation. Controllers and
%   estimators remain sensor-only during execution. Slip is the symmetric
%   longitudinal rolling-slip measure
%   (R*omega - vtan) / max(|R*omega|, |vtan|, slipSpeedMin), evaluated only at
%   contacting wheels. Leg-length margin is distance to the radial end-stop
%   range [0.215, 0.39] m. Failure-cause fields are evidence classifiers for
%   triage; borderline cases are reviewed with the saved traces before a
%   control/mechanism/estimation countermeasure is assigned.

arguments
    result struct
    options.slipSpeedMin (1, 1) double = 0.20
    options.contactSpeedMin (1, 1) double = 0.30
    options.legLimitTol (1, 1) double = 1.0e-3
    options.estimatorVxThreshold (1, 1) double = 0.10
    options.estimatorPitchThresholdDeg (1, 1) double = 5.0
    options.returnTraces (1, 1) logical = false
end

p = tachikoma3DParams();
pm = result.phaseMetrics;
t = pm.channels.time(:);
N = numel(t);
mode = pm.channels.mode(:);
pos = pm.channels.position;
vel = pm.channels.velocity;
normalF = pm.channels.normalForce;
contact = pm.channels.contact;
cpMode = tachikomaControllerParams('multibody_baseline');

metrics = struct();
metrics.seed = result.seed;
if isfield(result, 'scenario') && isstruct(result.scenario)
    metrics.scenario = result.scenario;
else
    metrics.scenario = struct();
end
metrics.modeEnd = pm.modeEnd;
metrics.finishReached = pm.finishReached;
metrics.finishTime = pm.finishTime;
metrics.liftoffTime = pm.liftoffTime;
metrics.landingTime = pm.landingTime;
metrics.minClearance = pm.minClearance;
metrics.minClearanceFront = pm.minClearanceFront;
metrics.minClearanceRear = pm.minClearanceRear;
metrics.wallPeakX = pm.wallPeakX;
metrics.wallPeakFlightX = pm.wallPeakFlightX;
metrics.peakPowerTotal = pm.peakPowerTotal;
metrics.bodyXEnd = result.summary.bodyXEnd;
metrics.bodyHeightEnd = result.summary.bodyHeightEnd;
metrics.bodyLateralEnd = result.summary.bodyLateralEnd;
metrics.maxAbsRollDeg = rad2deg(pm.maxAbsRoll);
metrics.maxAbsPitchDeg = rad2deg(pm.maxAbsPitch);
metrics.maxAbsYawDeg = rad2deg(pm.maxAbsYaw);
metrics.maxAbsRollPostLandingDeg = rad2deg(pm.maxAbsRollPostLanding);
metrics.maxAbsYawPostLandingDeg = rad2deg(pm.maxAbsYawPostLanding);
initialYawRad = 0.0;
if isfield(metrics.scenario, 'initialYawDeg') && ~isempty(metrics.scenario.initialYawDeg)
    initialYawRad = deg2rad(metrics.scenario.initialYawDeg);
elseif isfield(metrics.scenario, 'initialEulerRobotDeg') && numel(metrics.scenario.initialEulerRobotDeg) >= 3
    initialYawRad = deg2rad(metrics.scenario.initialEulerRobotDeg(3));
end
idxLandYaw = find(mode == cpMode.modeLand, 1, 'first');
if isempty(idxLandYaw)
    yawPost = pm.yawTrace(end);
else
    yawPost = pm.yawTrace(idxLandYaw:end);
end
yawDeviation = atan2(sin(yawPost - initialYawRad), cos(yawPost - initialYawRad));
metrics.initialYawDeg = rad2deg(initialYawRad);
metrics.maxAbsYawPostLandingDeviationDeg = rad2deg(max(abs(yawDeviation)));
metrics.rollEndDeg = rad2deg(pm.rollEnd);
metrics.pitchEndDeg = rad2deg(pm.pitchEnd);
metrics.yawEndDeg = rad2deg(pm.yawEnd);
metrics.liftoff = pm.liftoff;
metrics.landing = pm.landing;

idxCrouch = find(mode == cpMode.modeCrouch, 1, 'first');
idxFault = find(mode == cpMode.modeFault, 1, 'first');
metrics.jumpTriggerTime = NaN;
if ~isempty(idxCrouch)
    metrics.jumpTriggerTime = t(idxCrouch);
end
metrics.faultOccurred = ~isempty(idxFault);
metrics.faultTime = NaN;
metrics.faultType = "none";
if ~isempty(idxFault)
    metrics.faultTime = t(idxFault);
end

if isfield(result, 'estState') && ~isempty(result.estState)
    te = result.estState.Time(:);
    ed = result.estState.Data;
    truthVxE = interp1(t, vel(1, :).', te, 'linear', 'extrap');
    truthVzE = interp1(t, vel(3, :).', te, 'linear', 'extrap');
    truthZE = interp1(t, pos(3, :).', te, 'linear', 'extrap');
    truthPitchE = interp1(t, pm.pitchTrace(:), te, 'linear', 'extrap');
    truthRollE = interp1(t, pm.rollTrace(:), te, 'linear', 'extrap');
    truthYawE = interp1(t, pm.yawTrace(:), te, 'linear', 'extrap');
    valid = te >= 0.25;
    estVxErr = ed(:, 4) - truthVxE;
    metrics.maxAbsEstVxError = max(abs(estVxErr(valid)));
    metrics.maxAbsEstVzError = max(abs(ed(valid, 6) - truthVzE(valid)));
    metrics.maxAbsEstPitchErrorDeg = rad2deg(max(abs(ed(valid, 8) - truthPitchE(valid))));
    metrics.maxAbsEstRollErrorDeg = rad2deg(max(abs(ed(valid, 7) - truthRollE(valid))));
    metrics.maxAbsEstYawErrorDeg = rad2deg(max(abs(ed(valid, 9) - truthYawE(valid))));
    metrics.maxAbsEstHeightError = max(abs(ed(valid, 3) - truthZE(valid)));
    if isfinite(metrics.jumpTriggerTime)
        [~, it] = min(abs(te - metrics.jumpTriggerTime));
        metrics.jumpTriggerVxTruth = truthVxE(it);
        metrics.jumpTriggerVxEst = ed(it, 4);
        metrics.jumpTriggerVxError = estVxErr(it);
        metrics.jumpTriggerStepDistEst = ed(it, 58);
    else
        metrics.jumpTriggerVxTruth = NaN;
        metrics.jumpTriggerVxEst = NaN;
        metrics.jumpTriggerVxError = NaN;
        metrics.jumpTriggerStepDistEst = NaN;
    end
    if metrics.faultOccurred
        [~, ifaultE] = min(abs(te - metrics.faultTime));
        metrics.faultEstVxError = estVxErr(ifaultE);
        metrics.faultEstPitchErrorDeg = rad2deg(ed(ifaultE, 8) - truthPitchE(ifaultE));
        metrics.faultEstPitchDeg = rad2deg(ed(ifaultE, 8));
        metrics.faultEstHeight = ed(ifaultE, 3);
    else
        metrics.faultEstVxError = NaN;
        metrics.faultEstPitchErrorDeg = NaN;
        metrics.faultEstPitchDeg = NaN;
        metrics.faultEstHeight = NaN;
    end

    % End-stop evidence is a mechanism property, so use the noiseless raw
    % joint encoders rather than the filtered estimator state. The estimator
    % columns remain a fallback for older reduced logs.
    legLenTruth = encoderLegLengthTrace3D(result, p, N);
    if ~isempty(legLenTruth)
        legLen = interp1(t, legLenTruth, te, 'linear', 'extrap');
    else
        legLen = ed(:, 76:79);
    end
    lowerMargin = legLen - p.skeleton.geometry.legRadialMin;
    upperMargin = p.skeleton.geometry.legRadialMax - legLen;
    margin = min(lowerMargin, upperMargin);
    metrics.legLengthMinMarginPerLeg = min(margin, [], 1).';
    metrics.legLengthMinMargin = min(metrics.legLengthMinMarginPerLeg);
    metrics.legLengthLowerMinMarginPerLeg = min(lowerMargin, [], 1).';
    metrics.legLengthLowerMinMargin = min(metrics.legLengthLowerMinMarginPerLeg);
    metrics.legLengthUpperMinMarginPerLeg = min(upperMargin, [], 1).';
    metrics.legLengthUpperMinMargin = min(metrics.legLengthUpperMinMarginPerLeg);
    saturated = margin <= options.legLimitTol;
    lowerSaturated = lowerMargin <= options.legLimitTol;
    upperSaturated = upperMargin <= options.legLimitTol;
    modeAtEst = round(interp1(t, mode(:).', te, 'previous', 'extrap'));
    loadBearingMode = ismember(modeAtEst, [cpMode.modeDrive, cpMode.modeLand]);
    lowerLoadSaturated = lowerSaturated & loadBearingMode;
    dtEst = [diff(te); median(diff(te))];
    saturationTime = sum(dtEst .* double(saturated), 1).';
    lowerSaturationTime = sum(dtEst .* double(lowerSaturated), 1).';
    lowerLoadSaturationTime = sum(dtEst .* double(lowerLoadSaturated), 1).';
    upperSaturationTime = sum(dtEst .* double(upperSaturated), 1).';
    totalTime = max(te) - min(te);
    firstSaturationTime = inf(4, 1);
    firstLowerSaturationTime = inf(4, 1);
    firstLowerLoadSaturationTime = inf(4, 1);
    firstUpperSaturationTime = inf(4, 1);
    for leg = 1:4
        iFirst = find(saturated(:, leg), 1, 'first');
        if ~isempty(iFirst)
            firstSaturationTime(leg) = te(iFirst);
        end
        iFirst = find(lowerSaturated(:, leg), 1, 'first');
        if ~isempty(iFirst)
            firstLowerSaturationTime(leg) = te(iFirst);
        end
        iFirst = find(lowerLoadSaturated(:, leg), 1, 'first');
        if ~isempty(iFirst)
            firstLowerLoadSaturationTime(leg) = te(iFirst);
        end
        iFirst = find(upperSaturated(:, leg), 1, 'first');
        if ~isempty(iFirst)
            firstUpperSaturationTime(leg) = te(iFirst);
        end
    end
    metrics.legLengthSaturationTimePerLeg = saturationTime;
    metrics.legLengthSaturationFractionPerLeg = saturationTime / max(totalTime, eps);
    metrics.legLengthFirstSaturationTimePerLeg = firstSaturationTime;
    metrics.legLengthFirstSaturationTime = min(firstSaturationTime);
    metrics.legLengthLimitSaturation = any(saturationTime > 0.005);
    metrics.legLengthLowerSaturationTimePerLeg = lowerSaturationTime;
    metrics.legLengthLowerFirstSaturationTimePerLeg = firstLowerSaturationTime;
    metrics.legLengthLowerFirstSaturationTime = min(firstLowerSaturationTime);
    metrics.legLengthLowerLimitSaturation = any(lowerSaturationTime > 0.005);
    metrics.legLengthLowerLoadSaturationTimePerLeg = lowerLoadSaturationTime;
    metrics.legLengthLowerLoadFirstSaturationTimePerLeg = firstLowerLoadSaturationTime;
    metrics.legLengthLowerLoadFirstSaturationTime = min(firstLowerLoadSaturationTime);
    metrics.legLengthLowerLoadSaturation = any(lowerLoadSaturationTime > 0.005);
    metrics.legLengthUpperSaturationTimePerLeg = upperSaturationTime;
    metrics.legLengthUpperFirstSaturationTimePerLeg = firstUpperSaturationTime;
    metrics.legLengthUpperFirstSaturationTime = min(firstUpperSaturationTime);
    metrics.legLengthUpperLimitSaturation = any(upperSaturationTime > 0.005);
else
    metrics.maxAbsEstVxError = NaN;
    metrics.maxAbsEstVzError = NaN;
    metrics.maxAbsEstPitchErrorDeg = NaN;
    metrics.maxAbsEstRollErrorDeg = NaN;
    metrics.maxAbsEstYawErrorDeg = NaN;
    metrics.maxAbsEstHeightError = NaN;
    metrics.jumpTriggerVxTruth = NaN;
    metrics.jumpTriggerVxEst = NaN;
    metrics.jumpTriggerVxError = NaN;
    metrics.jumpTriggerStepDistEst = NaN;
    metrics.faultEstVxError = NaN;
    metrics.faultEstPitchErrorDeg = NaN;
    metrics.faultEstPitchDeg = NaN;
    metrics.faultEstHeight = NaN;
    metrics.legLengthMinMarginPerLeg = nan(4, 1);
    metrics.legLengthMinMargin = NaN;
    metrics.legLengthLowerMinMarginPerLeg = nan(4, 1);
    metrics.legLengthLowerMinMargin = NaN;
    metrics.legLengthUpperMinMarginPerLeg = nan(4, 1);
    metrics.legLengthUpperMinMargin = NaN;
    metrics.legLengthSaturationTimePerLeg = zeros(4, 1);
    metrics.legLengthSaturationFractionPerLeg = zeros(4, 1);
    metrics.legLengthFirstSaturationTimePerLeg = inf(4, 1);
    metrics.legLengthFirstSaturationTime = Inf;
    metrics.legLengthLimitSaturation = false;
    metrics.legLengthLowerSaturationTimePerLeg = zeros(4, 1);
    metrics.legLengthLowerFirstSaturationTimePerLeg = inf(4, 1);
    metrics.legLengthLowerFirstSaturationTime = Inf;
    metrics.legLengthLowerLimitSaturation = false;
    metrics.legLengthLowerLoadSaturationTimePerLeg = zeros(4, 1);
    metrics.legLengthLowerLoadFirstSaturationTimePerLeg = inf(4, 1);
    metrics.legLengthLowerLoadFirstSaturationTime = Inf;
    metrics.legLengthLowerLoadSaturation = false;
    metrics.legLengthUpperSaturationTimePerLeg = zeros(4, 1);
    metrics.legLengthUpperFirstSaturationTimePerLeg = inf(4, 1);
    metrics.legLengthUpperFirstSaturationTime = Inf;
    metrics.legLengthUpperLimitSaturation = false;
end

slopeDeg = 0.0;
if isfield(result, 'scenarioVariables') && isfield(result.scenarioVariables, 'tachikomaSlopeAngleDeg')
    slopeDeg = result.scenarioVariables.tachikomaSlopeAngleDeg;
end
slope = deg2rad(slopeDeg);
tangent = [cos(slope), 0.0, sin(slope)];
footVel = reshape(result.truthBus.footVelocity.Data, 4, 3, N);
wheelSurface = squeeze(pm.jointSpeed(:, 4, :)) * p.wheelRadius;
slip = nan(4, N);
vtanAll = nan(4, N);
for leg = 1:4
    fv = squeeze(footVel(leg, :, :)).';
    vtan = fv * tangent(:);
    vtanAll(leg, :) = vtan.';
    ws = wheelSurface(leg, :).';
    denom = max(max(abs(ws), abs(vtan)), options.slipSpeedMin);
    slip(leg, :) = (ws - vtan) ./ denom;
end
validSlip = contact & (max(abs(wheelSurface), abs(vtanAll)) > options.contactSpeedMin);
slipValues = slip(validSlip);
if isempty(slipValues)
    metrics.slipMaxAbs = NaN;
    metrics.slipMeanAbs = NaN;
    metrics.slipP95Abs = NaN;
    metrics.slipMaxAbsPerLeg = nan(4, 1);
else
    metrics.slipMaxAbs = max(abs(slipValues));
    metrics.slipMeanAbs = mean(abs(slipValues));
    metrics.slipP95Abs = prctile(abs(slipValues), 95);
    perLeg = nan(4, 1);
    for leg = 1:4
        vals = slip(leg, validSlip(leg, :));
        if ~isempty(vals)
            perLeg(leg) = max(abs(vals));
        end
    end
    metrics.slipMaxAbsPerLeg = perLeg;
end
if metrics.faultOccurred && isfinite(metrics.faultTime)
    preFaultTimeMask = t < metrics.faultTime - 0.02;
else
    preFaultTimeMask = true(size(t));
end
preFaultValid = validSlip & repmat(preFaultTimeMask(:).', 4, 1);
preFaultSlipValues = slip(preFaultValid);
if isempty(preFaultSlipValues)
    metrics.slipMaxAbsPreFault = NaN;
    metrics.slipMeanAbsPreFault = NaN;
else
    metrics.slipMaxAbsPreFault = max(abs(preFaultSlipValues));
    metrics.slipMeanAbsPreFault = mean(abs(preFaultSlipValues));
end

tangentF = reshape(result.truthBus.contactTangentForce.Data, 4, 3, N);
resultant = zeros(4, N);
for leg = 1:4
    tangentNorm = sqrt(sum(squeeze(tangentF(leg, :, :)).^2, 1));
    resultant(leg, :) = sqrt(normalF(leg, :).^2 + tangentNorm.^2);
end
metrics.peakNormalForcePerLeg = max(normalF, [], 2);
metrics.peakNormalForce = max(metrics.peakNormalForcePerLeg);
metrics.peakResultantForcePerLeg = max(resultant, [], 2);
metrics.peakSingleLegContactForce = max(metrics.peakResultantForcePerLeg);

footPos = reshape(result.truthBus.footPosition.Data, 4, 3, N);
verticalMoment = zeros(N, 1);
tractionMoment = zeros(N, 1);
for k = 1:N
    dx = footPos(:, 1, k) - pos(1, k);
    dz = footPos(:, 3, k) - pos(3, k);
    fz = normalF(:, k);
    fx = tangentF(:, 1, k);
    verticalMoment(k) = sum(dx .* fz);
    tractionMoment(k) = -sum(dz .* fx);
end
netMoment = verticalMoment + tractionMoment;
metrics.peakAbsNetPitchMoment = max(abs(netMoment));
metrics.peakAbsNetPitchMomentPreFault = max(abs(netMoment(preFaultTimeMask)));

decelMask = false(N, 1);
if isfield(result, 'ctrlOut') && ~isempty(result.ctrlOut)
    tc = result.ctrlOut.Time(:);
    cd = result.ctrlOut.Data;
    vdes = cd(:, 52);
    decreasing = [false; diff(vdes) < -1e-7];
    decelMask = interp1(tc, double(decreasing), t, 'previous', 'extrap') > 0.5;
end
if any(decelMask)
    metrics.peakAbsNetPitchMomentDeceleration = max(abs(netMoment(decelMask)));
else
    metrics.peakAbsNetPitchMomentDeceleration = NaN;
end

wheelTorque = squeeze(pm.actuatorTorque(:, 4, :));
metrics.peakWheelTorquePerLeg = max(abs(wheelTorque), [], 2);
metrics.maxAbsWheelTorque = max(metrics.peakWheelTorquePerLeg);
wheelMotorTorque = squeeze(pm.actuatorMotorTorque(:, 4, :));
metrics.peakWheelMotorTorquePerLeg = max(abs(wheelMotorTorque), [], 2);
metrics.maxAbsWheelMotorTorque = max(metrics.peakWheelMotorTorquePerLeg);
metrics.peakJointTorque = pm.peakJointTorque;
metrics.peakJointPower = pm.peakJointPower;
wheelLimit = squeeze(pm.actuatorTorqueLimit(:, 4, :));
validLimit = isfinite(wheelLimit) & wheelLimit > 0;
wheelRatio = nan(size(wheelMotorTorque));
wheelRatio(validLimit) = abs(wheelMotorTorque(validLimit)) ./ wheelLimit(validLimit);
metrics.peakWheelEnvelopeRatioPerLeg = max(wheelRatio, [], 2);
metrics.peakWheelEnvelopeRatio = max(metrics.peakWheelEnvelopeRatioPerLeg);

cp4 = tachikomaController4LegParams('multibody');
if metrics.faultOccurred
    if abs(metrics.faultEstPitchDeg) >= rad2deg(cp4.maxAbsPitch) - 0.2
        metrics.faultType = "estimated pitch limit";
    elseif metrics.faultEstHeight < 0.105 || metrics.faultEstHeight > 1.495
        metrics.faultType = "estimated height limit";
    else
        metrics.faultType = "fault transition (cause at threshold boundary)";
    end
elseif ~metrics.finishReached && metrics.modeEnd ~= cpMode.modeDrive
    metrics.faultType = "incomplete without FAULT";
end

failureObserved = metrics.faultOccurred || ...
    (~metrics.finishReached && metrics.modeEnd ~= cpMode.modeDrive);
triggerEstimatorEvidence = abs(metrics.jumpTriggerVxError) > options.estimatorVxThreshold;
falsePitchFaultEvidence = metrics.faultOccurred && metrics.faultType == "estimated pitch limit" && ...
    metrics.faultEstPitchErrorDeg > options.estimatorPitchThresholdDeg;
incompleteEstimatorEvidence = ~metrics.faultOccurred && failureObserved && ...
    metrics.maxAbsEstVxError > 2.0 * options.estimatorVxThreshold;
estimatorEvidence = triggerEstimatorEvidence || falsePitchFaultEvidence || incompleteEstimatorEvidence;
legSaturationCausal = metrics.legLengthLowerLoadSaturation && failureObserved && ...
    (~metrics.faultOccurred || metrics.legLengthLowerLoadFirstSaturationTime < metrics.faultTime - 0.02);
if legSaturationCausal
    metrics.failureCausePrimary = "leg-length-limit saturation";
    metrics.countermeasureOwner = "control+mechanism (leg-length recovery/stroke)";
elseif estimatorEvidence && failureObserved
    metrics.failureCausePrimary = "estimation-error evidence";
    metrics.countermeasureOwner = "estimation";
elseif failureObserved
    metrics.failureCausePrimary = "control/mechanism dynamic failure";
    metrics.countermeasureOwner = "control or mechanism";
else
    metrics.failureCausePrimary = "none";
    metrics.countermeasureOwner = "none";
end
metrics.estimatorFailureEvidence = estimatorEvidence;

if options.returnTraces
    metrics.traces = struct('time', t, 'mode', mode, 'slip', slip, ...
        'validSlip', validSlip, 'wheelSurfaceSpeed', wheelSurface, ...
        'wheelCenterTangentSpeed', vtanAll, 'normalForce', normalF, ...
        'resultantForce', resultant, 'verticalPitchMoment', verticalMoment, ...
        'tractionPitchMoment', tractionMoment, 'netPitchMoment', netMoment, ...
        'decelerationMask', decelMask);
end
end

function legLen = encoderLegLengthTrace3D(result, p, N)
%ENCODERLEGLENGTHTRACE3D Noiseless radial leg lengths from raw encoders.
%   Raw columns are hip-roll/hip-pitch/knee-relative positions. The actuator
%   coordinate uses knee absolute angle hipPitch+kneeRel. Radial length is
%   independent of hip roll in this kinematic chain.
legLen = [];
if ~isfield(result, 'sensRaw') || isempty(result.sensRaw)
    return;
end
raw = result.sensRaw;
if size(raw, 1) < 142 || size(raw, 2) < N
    return;
end
linkLen = p.skeleton.geometry.thighLength;
legLen = nan(N, 4);
for leg = 1:4
    base = 22 + (leg - 1) * 40;
    hipPitch = raw(base + 1, 1:N);
    kneeAbs = hipPitch + raw(base + 2, 1:N);
    x0 = linkLen * (sin(hipPitch) + sin(kneeAbs));
    z0 = -linkLen * (cos(hipPitch) + cos(kneeAbs));
    legLen(:, leg) = sqrt(x0.^2 + z0.^2).';
end
end
