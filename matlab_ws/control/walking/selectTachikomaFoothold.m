function selection = selectTachikomaFoothold(legIndex, context, options)
%SELECTTACHIKOMAFOOTHOLD Raibert-style foothold with terrain-aware local search.
%   The nominal touchdown is the Raibert placement: symmetric stance motion
%   about the hip, velocity-error feedback, and yaw-rate compensation. A local
%   neighborhood is then rescored every step by terrain footability,
%   kinematic reachability at the predicted touchdown pose, interference with
%   the other feet, and deviation from the nominal point (Focchi 2018 style).
%   Positions are expressed in the gravity-aligned body-yaw frame centered on
%   the body, which matches the robot-centric height-map frame.

arguments
    legIndex (1, 1) double
    context struct
    options.searchRadius (1, 1) double = 0.04
    options.searchStep (1, 1) double = 0.01
    options.footabilityWeight (1, 1) double = 4.0
    options.deviationWeight (1, 1) double = 18.0
    options.interferenceWeight (1, 1) double = 6.0
    options.minFootSpacing (1, 1) double = 0.09
    options.reachabilityMarginDeg (1, 1) double = 4.0
    options.skeleton struct = tachikomaSkeletonParams()
end

skeleton = options.skeleton;
g = skeleton.geometry;
gait = context.gait;
stanceDuration = gait.dutyFactor * gait.cyclePeriod;
velocity = context.bodyVelocityXY(:).';
command = context.velocityCommand(:).';
yawRate = command(3);
hipXY = g.hipPositions(legIndex, 1:2);

% Raibert placement: the foothold leads the hip by half the stance travel so
% the leg strokes symmetrically, plus a velocity-error feedback term and the
% rotational sweep of the hip under yaw rate.
velocityError = velocity - command(1:2);
nominal = hipXY + 0.5 * stanceDuration * velocity + ...
    gait.velocityFeedbackGain * velocityError;
rotationSweep = 0.5 * stanceDuration * yawRate * [-hipXY(2), hipXY(1)];
nominal = nominal + gait.yawRateFeedbackGain / max(0.5 * gait.cyclePeriod, 1e-9) * rotationSweep;

hasMap = isfield(context, 'terrainFeatures') && ~isempty(context.terrainFeatures);
nominalHeight = footholdHeightAt(context, nominal, 0.0);

elbowSigns = [1.0; 1.0; -1.0; -1.0];
touchdownLead = context.timeToTouchdown + 0.5 * stanceDuration;
predictedBodyAdvance = velocity * touchdownLead;

candidates = nominal;
offsets = -options.searchRadius:options.searchStep:options.searchRadius;
if hasMap && numel(offsets) > 1
    [ox, oy] = meshgrid(offsets, offsets);
    inside = ox(:).^2 + oy(:).^2 <= options.searchRadius^2 + 1e-12;
    grid = [ox(inside), oy(inside)];
    candidates = [nominal; nominal + grid];
    candidates = unique(round(candidates / max(options.searchStep, 1e-9)) * max(options.searchStep, 1e-9), 'rows');
end

bestScore = -Inf;
bestXY = nominal;
bestHeight = nominalHeight;
bestDiagnostics = struct('footability', 1.0, 'reachable', true, 'spacing', Inf, 'deviation', 0.0);
scoreTable = zeros(size(candidates, 1), 1);
for k = 1:size(candidates, 1)
    xy = candidates(k, :);
    height = footholdHeightAt(context, xy, nominalHeight);

    footability = 1.0;
    if hasMap
        footability = sampleTerrainLayer(context.terrainFeatures.footability, ...
            context.terrainFeatures, xy);
    end

    spacing = Inf;
    for other = 1:4
        if other == legIndex || ~context.footholdActive(other)
            continue;
        end
        spacing = min(spacing, norm(xy - context.footholdsXY(other, :)));
    end
    spacingScore = min(spacing / max(options.minFootSpacing, 1e-9), 1.0);

    % Reachability at the predicted touchdown pose: the body advances while
    % the leg swings, so the foothold moves backward in the body frame. The
    % inverse-kinematics check is hip-centered, so the hip offset in the
    % touchdown body frame is subtracted here.
    relativeXY = xy - predictedBodyAdvance;
    wheelCenterZ = height + g.wheelRadius;
    footBodyZ = wheelCenterZ - context.bodyHeight;
    footHipCentered = [relativeXY - hipXY, footBodyZ];
    [within, ~, ikDiag] = tachikomaFootIkWithinLimits(footHipCentered, elbowSigns(legIndex), skeleton);
    marginDeg = min([ ...
        ikDiag.hipRollDeg - skeleton.joints.hipRoll.limitDeg(1), ...
        skeleton.joints.hipRoll.limitDeg(2) - ikDiag.hipRollDeg, ...
        ikDiag.hipPitchDeg - skeleton.joints.hipPitch.limitDeg(1), ...
        skeleton.joints.hipPitch.limitDeg(2) - ikDiag.hipPitchDeg, ...
        ikDiag.kneeInteriorDeg - skeleton.joints.knee.limitDeg(1), ...
        skeleton.joints.knee.limitDeg(2) - ikDiag.kneeInteriorDeg]);
    reachable = within && marginDeg >= options.reachabilityMarginDeg;

    deviation = norm(xy - nominal);
    score = options.footabilityWeight * footability + ...
        2.0 * spacingScore - ...
        options.deviationWeight * deviation;
    if ~reachable
        score = score - 100.0;
    end
    if footability <= 0.0 && hasMap
        score = score - 50.0;
    end
    scoreTable(k) = score;
    if score > bestScore
        bestScore = score;
        bestXY = xy;
        bestHeight = height;
        bestDiagnostics = struct('footability', footability, 'reachable', reachable, ...
            'spacing', spacing, 'deviation', deviation, 'marginDeg', marginDeg);
    end
end

selection = struct();
selection.legIndex = legIndex;
selection.xy = bestXY;
selection.height = bestHeight;
selection.nominalXY = nominal;
selection.nominalHeight = nominalHeight;
selection.score = bestScore;
selection.diagnostics = bestDiagnostics;
selection.usedHeightMap = hasMap;
selection.candidateCount = size(candidates, 1);
end

function height = footholdHeightAt(context, xy, fallback)
if isfield(context, 'terrainFeatures') && ~isempty(context.terrainFeatures) && ...
        isfield(context.terrainFeatures, 'height')
    height = sampleTerrainLayer(context.terrainFeatures.height, context.terrainFeatures, xy);
    if ~isfinite(height)
        height = fallback;
    end
else
    height = fallback;
end
end

function value = sampleTerrainLayer(layer, features, xy)
% Bilinear sample of a robot-centric map layer at body-frame position xy.
xv = features.xVector(:).';
yv = features.yVector(:);
ix = (xy(1) - xv(1)) / features.resolution + 1;
iy = (xy(2) - yv(1)) / features.resolution + 1;
if ix < 1 || ix > numel(xv) || iy < 1 || iy > numel(yv)
    value = NaN;
    return;
end
x0 = min(max(floor(ix), 1), numel(xv) - 1);
y0 = min(max(floor(iy), 1), numel(yv) - 1);
fx = min(max(ix - x0, 0), 1);
fy = min(max(iy - y0, 0), 1);
z00 = layer(y0, x0);
z01 = layer(y0, x0 + 1);
z10 = layer(y0 + 1, x0);
z11 = layer(y0 + 1, x0 + 1);
if any(~isfinite([z00, z01, z10, z11]))
    finite = isfinite([z00, z01, z10, z11]);
    if ~any(finite)
        value = NaN;
        return;
    end
    fillValue = mean([z00, z01, z10, z11], 'omitnan');
    if ~isfinite(z00), z00 = fillValue; end
    if ~isfinite(z01), z01 = fillValue; end
    if ~isfinite(z10), z10 = fillValue; end
    if ~isfinite(z11), z11 = fillValue; end
end
value = (1 - fx) * (1 - fy) * z00 + fx * (1 - fy) * z01 + ...
    (1 - fx) * fy * z10 + fx * fy * z11;
end
