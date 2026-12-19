function contacts = optimizeTachikomaStanceContacts(bodyHeight, rollDeg, pitchDeg, options)
%OPTIMIZETACHIKOMASTANCECONTACTS Choose gait-ready nominal contact positions.
%   The search moves each wheel contact away from the point below its hip by
%   the smallest horizontal amount that keeps all leg joints inside margins
%   from their limits. This represents a deliberate pre-step foot placement.
%   The resulting contacts are then held fixed for a static feasible-region
%   scan; they are not continuously re-optimized during that scan.

arguments
    bodyHeight (1, 1) double = 0.34
    rollDeg (1, 1) double = 0.0
    pitchDeg (1, 1) double = 0.0
    options.xSearch (:, 1) double = (-0.12:0.005:0.12).'
    options.ySearch (:, 1) double = (-0.05:0.005:0.05).'
    options.jointMarginDeg (1, 1) double = 3.0
    options.skeleton struct = tachikomaSkeletonParams()
end

skeleton = options.skeleton;
g = skeleton.geometry;
rotation = eulerToRotationMatrix3D([deg2rad(rollDeg); deg2rad(pitchDeg); 0.0]);
elbowSigns = [1.0; 1.0; -1.0; -1.0];
contactXY = zeros(4, 2);
offsetsOut = zeros(4, 2);
details = cell(4, 1);
for leg = 1:4
    hipBody = g.hipPositions(leg, :).';
    hipWorld = [0.0; 0.0; bodyHeight] + rotation * hipBody;
    bestCost = Inf;
    bestOffset = [0.0, 0.0];
    bestDiagnostics = [];
    found = false;
    for ix = 1:numel(options.xSearch)
        for iy = 1:numel(options.ySearch)
            offset = [options.xSearch(ix), options.ySearch(iy)];
            wheelCenterWorld = [g.hipPositions(leg, 1) + offset(1); ...
                g.hipPositions(leg, 2) + offset(2); g.wheelRadius];
            footBody = (rotation.' * (wheelCenterWorld - hipWorld)).';
            [within, ~, diagnostics] = tachikomaFootIkWithinLimits(footBody, elbowSigns(leg), skeleton);
            if ~within || ~hasJointMargin(diagnostics, skeleton, options.jointMarginDeg)
                continue;
            end
            centerCost = jointCenterCost(diagnostics, skeleton);
            displacementCost = 10.0 * norm(offset);
            cost = displacementCost + centerCost;
            if cost < bestCost
                bestCost = cost;
                bestOffset = offset;
                bestDiagnostics = diagnostics;
                found = true;
            end
        end
    end
    if ~found
        % Fall back to the nominal contact. The caller will report the exact
        % infeasible joint rather than hiding the failure.
        bestOffset = [0.0, 0.0];
    end
    contactXY(leg, :) = g.hipPositions(leg, 1:2) + bestOffset;
    offsetsOut(leg, :) = bestOffset;
    details{leg} = struct('foundWithMargin', found, 'offset', bestOffset, ...
        'cost', bestCost, 'diagnostics', bestDiagnostics);
end

contacts = struct();
contacts.xy = contactXY;
contacts.offsetFromHipXY = offsetsOut;
contacts.details = details;
contacts.bodyHeight = bodyHeight;
contacts.rollDeg = rollDeg;
contacts.pitchDeg = pitchDeg;
contacts.jointMarginDeg = options.jointMarginDeg;
end

function inside = hasJointMargin(diagnostics, skeleton, marginDeg)
inside = diagnostics.withinHipRoll && diagnostics.withinHipPitch && diagnostics.withinKnee && ...
    diagnostics.hipRollDeg >= skeleton.joints.hipRoll.limitDeg(1) + marginDeg && ...
    diagnostics.hipRollDeg <= skeleton.joints.hipRoll.limitDeg(2) - marginDeg && ...
    diagnostics.hipPitchDeg >= skeleton.joints.hipPitch.limitDeg(1) + marginDeg && ...
    diagnostics.hipPitchDeg <= skeleton.joints.hipPitch.limitDeg(2) - marginDeg && ...
    diagnostics.kneeInteriorDeg >= skeleton.joints.knee.limitDeg(1) + marginDeg && ...
    diagnostics.kneeInteriorDeg <= skeleton.joints.knee.limitDeg(2) - marginDeg;
end

function cost = jointCenterCost(diagnostics, skeleton)
rollCenter = mean(skeleton.joints.hipRoll.limitDeg);
pitchCenter = mean(skeleton.joints.hipPitch.limitDeg);
kneeCenter = mean(skeleton.joints.knee.limitDeg);
cost = 0.02 * ((diagnostics.hipRollDeg - rollCenter) / 45.0)^2 + ...
    0.02 * ((diagnostics.hipPitchDeg - pitchCenter) / 60.0)^2 + ...
    0.02 * ((diagnostics.kneeInteriorDeg - kneeCenter) / 45.0)^2;
end
