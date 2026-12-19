function turn = computeTachikomaTurnStepLimit(bodyHeight, options)
%COMPUTETACHIKOMATURNSTEPLIMIT Kinematic in-place-turn angle per placement cycle.
%   The scan rotates the nominal four-hip contact formation about the body
%   center and checks whether every final hip-relative foot position is inside
%   the authoritative joint limits. It is a geometric maximum for one complete
%   foothold-update cycle. Stability, inter-leg collision, wheel scrub forces,
%   and gait sequencing are not part of this upper bound.

arguments
    bodyHeight (1, 1) double = 0.34
    options.maxAngleDeg (1, 1) double = 90.0
    options.angleStepDeg (1, 1) double = 0.1
    options.skeleton struct = tachikomaSkeletonParams()
end

skeleton = options.skeleton;
g = skeleton.geometry;
verticalSeparation = bodyHeight - g.wheelRadius;
elbowSigns = [1.0; 1.0; -1.0; -1.0];
angles = 0.0:options.angleStepDeg:options.maxAngleDeg;
resultCcw = scanDirection(1.0, angles, verticalSeparation, elbowSigns, skeleton);
resultCw = scanDirection(-1.0, angles, verticalSeparation, elbowSigns, skeleton);

turn = struct();
turn.bodyHeight = bodyHeight;
turn.ccwMaxDeg = resultCcw.maxDeg;
turn.cwMaxDeg = resultCw.maxDeg;
turn.maxAbsDeg = min(resultCcw.maxDeg, resultCw.maxDeg);
turn.limitingLegCcw = resultCcw.limitingLeg;
turn.limitingLegCw = resultCw.limitingLeg;
turn.firstFailureCcw = resultCcw.firstFailure;
turn.firstFailureCw = resultCw.firstFailure;
turn.recommendedGateDeg = min(20.0, 0.5 * turn.maxAbsDeg);
turn.assumption = "body-center fixed, complete foothold-update cycle, no collision/stability margin";
end

function result = scanDirection(signUse, angles, verticalSeparation, elbowSigns, skeleton)
hips = skeleton.geometry.hipPositions;
result = struct('maxDeg', 0.0, 'limitingLeg', 0, 'firstFailure', NaN);
for angleDeg = angles
    psi = signUse * deg2rad(angleDeg);
    rotationMinusPsi = [cos(psi), sin(psi); -sin(psi), cos(psi)];
    allWithin = true;
    limitingLeg = 0;
    for leg = 1:4
        hipXY = hips(leg, 1:2).';
        displacement = rotationMinusPsi * hipXY - hipXY;
        footPosition = [displacement(1), displacement(2), -verticalSeparation];
        within = tachikomaFootIkWithinLimits(footPosition, elbowSigns(leg), skeleton);
        if ~within
            allWithin = false;
            limitingLeg = leg;
            break;
        end
    end
    if allWithin
        result.maxDeg = angleDeg;
    else
        result.limitingLeg = limitingLeg;
        result.firstFailure = angleDeg;
        return;
    end
end
result.limitingLeg = 0;
result.firstFailure = NaN;
end
