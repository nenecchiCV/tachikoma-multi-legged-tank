function reach = computeTachikomaWalkingReach(bodyHeight, rollDeg, pitchDeg, strideLength, options)
%COMPUTETACHIKOMAWALKINGREACH Scan kinematic terrain-height reach for walking.
%   Positive reach is the maximum local terrain rise for which each front/rear
%   leg pair still has a kinematically valid adaptive foothold. Negative reach
%   is the maximum local terrain depression magnitude while reserving the
%   specified stride opening. The model uses flat-ground gait-ready contacts,
%   exact rigid-body hip positions for the commanded roll/pitch posture, and
%   the authoritative equal-link IK. It is a kinematic envelope, not a
%   stability proof.

arguments
    bodyHeight (1, 1) double = 0.34
    rollDeg (1, 1) double = 0.0
    pitchDeg (1, 1) double = 0.0
    strideLength (1, 1) double = 0.12
    options.scanStep (1, 1) double = 0.001
    options.scanMax (1, 1) double = 0.20
    options.lateralReserve (1, 1) double = 0.01
    options.skeleton struct = tachikomaSkeletonParams()
end

skeleton = options.skeleton;
stanceContacts = optimizeTachikomaStanceContacts(bodyHeight, rollDeg, pitchDeg, skeleton=skeleton);
verticalSeparation = bodyHeight - skeleton.geometry.wheelRadius;
scan = 0.0:options.scanStep:options.scanMax;
positiveReach = 0.0;
negativeReach = 0.0;
positiveLimitReason = "scan maximum";
negativeLimitReason = "scan maximum";
positiveStopped = false;
negativeStopped = false;

for k = 2:numel(scan)
    delta = scan(k);
    if ~positiveStopped
        if positiveTerrainReachable(delta, bodyHeight, rollDeg, pitchDeg, skeleton, stanceContacts.xy)
            positiveReach = delta;
        else
            positiveLimitReason = "joint or radial limit";
            positiveStopped = true;
        end
    end
    if ~negativeStopped
        reserveX = 0.5 * strideLength;
        if negativeTerrainReachable(delta, reserveX, options.lateralReserve, ...
                bodyHeight, rollDeg, pitchDeg, skeleton, stanceContacts.xy)
            negativeReach = delta;
        else
            negativeLimitReason = "joint, radial, or stride-reserve limit";
            negativeStopped = true;
        end
    end
    if positiveStopped && negativeStopped
        break;
    end
end

symmetricHeight = min(positiveReach, negativeReach);
reach = struct();
reach.bodyHeight = bodyHeight;
reach.rollDeg = rollDeg;
reach.pitchDeg = pitchDeg;
reach.strideLength = strideLength;
reach.verticalSeparation = verticalSeparation;
reach.positiveReach = positiveReach;
reach.negativeReach = negativeReach;
reach.symmetricHeight = symmetricHeight;
reach.positiveLimitReason = positiveLimitReason;
reach.negativeLimitReason = negativeLimitReason;
reach.lateralReserve = options.lateralReserve;
reach.stanceContactXY = stanceContacts.xy;
end

function reachable = positiveTerrainReachable(delta, bodyHeight, rollDeg, pitchDeg, skeleton, contactXY)
% Positive terrain uses an adaptive foothold search: the scan asks whether a
% kinematically valid placement exists, not whether a particular stepping
% sequence is stable. All four legs are checked because roll makes the left
% and right hip heights different.
xGrid = -0.18:0.01:0.12;
yGrid = -0.04:0.02:0.04;
configurations = [1.0, 1.0; 1.0, 2.0; -1.0, 3.0; -1.0, 4.0]; % elbow sign, leg
rotation = postureRotation(rollDeg, pitchDeg);
reachable = true;
for ic = 1:size(configurations, 1)
    elbowSign = configurations(ic, 1);
    leg = configurations(ic, 2);
    branchReachable = false;
    for ix = 1:numel(xGrid)
        for iy = 1:numel(yGrid)
            footBody = footVectorInBody(bodyHeight, rotation, skeleton, leg, contactXY, ...
                [xGrid(ix), yGrid(iy), delta]);
            if tachikomaFootIkWithinLimits(footBody, elbowSign, skeleton)
                branchReachable = true;
                break;
            end
        end
        if branchReachable
            break;
        end
    end
    if ~branchReachable
        reachable = false;
        return;
    end
end
end

function reachable = negativeTerrainReachable(delta, reserveX, reserveY, ...
    bodyHeight, rollDeg, pitchDeg, skeleton, contactXY)
% Negative terrain reserves the nominal stride opening, with front feet
% forward and rear feet backward in world/body x.
rotation = postureRotation(rollDeg, pitchDeg);
configurations = [1.0, reserveX, 1.0; 1.0, reserveX, 2.0; ...
    -1.0, -reserveX, 3.0; -1.0, -reserveX, 4.0];
yOffsets = unique([0.0, reserveY, -reserveY]);
reachable = true;
for ic = 1:size(configurations, 1)
    elbowSign = configurations(ic, 1);
    strideOffsetX = configurations(ic, 2);
    leg = configurations(ic, 3);
    for iy = 1:numel(yOffsets)
        footBody = footVectorInBody(bodyHeight, rotation, skeleton, leg, contactXY, ...
            [strideOffsetX, yOffsets(iy), -delta]);
        within = tachikomaFootIkWithinLimits(footBody, elbowSign, skeleton);
        if ~within
            reachable = false;
            return;
        end
    end
end
end

function footBody = footVectorInBody(bodyHeight, rotation, skeleton, leg, contactXY, footOffsetWorld)
hipBody = skeleton.geometry.hipPositions(leg, :).';
bodyCenterWorld = [0.0; 0.0; bodyHeight];
hipWorld = bodyCenterWorld + rotation * hipBody;
nominalFootWorld = [contactXY(leg, 1); contactXY(leg, 2); skeleton.geometry.wheelRadius];
targetFootWorld = nominalFootWorld + footOffsetWorld(:);
footBody = (rotation.' * (targetFootWorld - hipWorld)).';
end

function rotation = postureRotation(rollDeg, pitchDeg)
rotation = eulerToRotationMatrix3D([deg2rad(rollDeg); deg2rad(pitchDeg); 0.0]);
end
