function evaluation = evaluate_step_jump(result)
%EVALUATE_STEP_JUMP Evaluate the step-jump scenario using truth-only metrics.
%   This function is evaluation-only and is never called by the controller.

if isfield(result, 'commonSignalVersion')
    % Adapt the common regression schema to the planar evaluator fields.
    adapted = struct();
    adapted.params = result.params;
    adapted.controllerParams = result.controllerParams;
    adapted.time = result.time;
    adapted.truth = struct('state', result.truth.state, 'mode', result.mode, ...
        'normalForce', result.contact.normalForce, 'wallForce', result.contact.wallForce, ...
        'legPower', result.truth.legPower);
    adapted.estimated = struct('state', result.estimated.state);
    result = adapted;
end

p = result.params;
cp = result.controllerParams;
t = result.time;
X = result.truth.state;
mode = result.truth.mode;
N = result.truth.normalForce;
W = result.truth.wallForce;
E = result.estimated.state;

evaluation = struct();

idxCrossF = find(X(7, :) >= p.stepX, 1, 'first');
idxCrossR = find(X(11, :) >= p.stepX, 1, 'first');

crossingHeightF = NaN;
crossingHeightR = NaN;
airborneAtCrossingF = false;
airborneAtCrossingR = false;
if ~isempty(idxCrossF)
    crossingHeightF = X(8, idxCrossF);
    airborneAtCrossingF = N(1, idxCrossF) < p.contactThreshold;
end
if ~isempty(idxCrossR)
    crossingHeightR = X(12, idxCrossR);
    airborneAtCrossingR = N(2, idxCrossR) < p.contactThreshold;
end

if isfinite(crossingHeightF) && isfinite(crossingHeightR)
    clearanceMargin = min(crossingHeightF, crossingHeightR) - p.stepHeight;
else
    clearanceMargin = -inf;
end

finalIdx = size(X, 2);
finalBodyZ = X(2, finalIdx);
finalTheta = X(3, finalIdx);
finalFootX = [X(7, finalIdx); X(11, finalIdx)];
finalFootZ = [X(8, finalIdx); X(12, finalIdx)];
finalOnStep = all(finalFootX > p.stepX + 0.02) && ...
    all(abs(finalFootZ - p.stepHeight) < 0.05);

idxFlight = find(mode == cp.modeFlight, 1, 'first');
idxLand = find(mode == cp.modeLand, 1, 'first');
idxFinish = find(mode == cp.modeFinish, 1, 'first');

liftoffTime = NaN;
landingTime = NaN;
finishTime = NaN;
if ~isempty(idxFlight)
    liftoffTime = t(idxFlight);
end
if ~isempty(idxLand)
    landingTime = t(idxLand);
end
if ~isempty(idxFinish)
    finishTime = t(idxFinish);
end

err = E - X(1:6, :);
rmseZ = sqrt(mean(err(2, :) .^ 2));
rmseVz = sqrt(mean(err(5, :) .^ 2));
rmseVx = sqrt(mean(err(4, :) .^ 2));
rmseTheta = sqrt(mean(err(3, :) .^ 2));
maxAbsErrZ = max(abs(err(2, :)));

peakLegPower = max(result.truth.legPower, [], 2);
peakNormal = max(N, [], 2);
wallPeak = max(abs(W), [], 'all');
maxVz = max(X(5, :));
maxBodyZ = max(X(2, :));
maxFootZ = max(max(X(8, :)), max(X(12, :)));

heightRef = p.stepHeight + p.legNom;
finalHeightOk = abs(finalBodyZ - heightRef) < 0.08;
finalPitchOk = abs(finalTheta) < 0.10;
crossingOk = isfinite(clearanceMargin) && clearanceMargin > 0.010 && ...
    airborneAtCrossingF && airborneAtCrossingR;
wallOk = wallPeak < 150.0;
finiteOk = all(isfinite(X(:)));
finishOk = ~isempty(idxFinish);

evaluation.crossingHeight = [crossingHeightF; crossingHeightR];
evaluation.airborneAtCrossing = [airborneAtCrossingF; airborneAtCrossingR];
evaluation.clearanceMargin = clearanceMargin;
evaluation.finalOnStep = finalOnStep;
evaluation.finalHeightOk = finalHeightOk;
evaluation.finalPitchOk = finalPitchOk;
evaluation.crossingOk = crossingOk;
evaluation.wallOk = wallOk;
evaluation.finishOk = finishOk;
evaluation.finiteOk = finiteOk;
evaluation.success = finalOnStep && finalHeightOk && finalPitchOk && ...
    crossingOk && wallOk && finishOk && finiteOk;

evaluation.finalBodyZ = finalBodyZ;
evaluation.finalTheta = finalTheta;
evaluation.finalFootX = finalFootX;
evaluation.finalFootZ = finalFootZ;
evaluation.liftoffTime = liftoffTime;
evaluation.landingTime = landingTime;
evaluation.finishTime = finishTime;
evaluation.rmseZ = rmseZ;
evaluation.rmseVz = rmseVz;
evaluation.rmseVx = rmseVx;
evaluation.rmseTheta = rmseTheta;
evaluation.maxAbsErrZ = maxAbsErrZ;
evaluation.peakLegPower = peakLegPower;
evaluation.peakNormal = peakNormal;
evaluation.wallPeak = wallPeak;
evaluation.maxVz = maxVz;
evaluation.maxBodyZ = maxBodyZ;
evaluation.maxFootZ = maxFootZ;
end
