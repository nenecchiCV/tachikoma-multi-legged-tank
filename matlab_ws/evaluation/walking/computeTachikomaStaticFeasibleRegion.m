function region = computeTachikomaStaticFeasibleRegion(bodyHeight, rollDeg, pitchDeg, options)
%COMPUTETACHIKOMASTATICFEASIBLEREGION Estimate quasi-static COM feasible extents.
%   The scan keeps the four wheel contacts at their nominal hip x/y positions
%   on flat ground and translates the body-center/COM projection. A candidate
%   is feasible when all four legs satisfy joint limits and a vertical-force
%   distribution exists that satisfies force/moment balance within continuous
%   actuator torque limits. Horizontal contact forces are conservatively set
%   to zero, so friction cones are satisfied whenever nonnegative normal
%   forces exist. This is a Stage-1 inner approximation of the feasible-region
%   concept in Orsolino et al. 2020, not a motion-planning certificate.

arguments
    bodyHeight (1, 1) double = 0.34
    rollDeg (1, 1) double = 0.0
    pitchDeg (1, 1) double = 0.0
    options.maxOffset (1, 1) double = 0.30
    options.offsetStep (1, 1) double = 0.005
    options.torqueLimit (1, 1) double = NaN
    options.normalForceMinimum (1, 1) double = 0.0
    options.skeleton struct = tachikomaSkeletonParams()
end

stanceContacts = optimizeTachikomaStanceContacts(bodyHeight, rollDeg, pitchDeg, ...
    skeleton=options.skeleton);
offsets = 0.0:options.offsetStep:options.maxOffset;
directions = struct('name', {"xPlus", "xMinus", "yPlus", "yMinus"}, ...
    'vector', {[1, 0], [-1, 0], [0, 1], [0, -1]});
extents = struct();
limiting = struct();
for k = 1:numel(directions)
    farthest = 0.0;
    firstFailure = NaN;
    for r = offsets
        xy = r * directions(k).vector;
        support = evaluateTachikomaStaticSupport(bodyHeight, rollDeg, pitchDeg, xy, ...
            skeleton=options.skeleton, torqueLimit=options.torqueLimit, ...
            normalForceMinimum=options.normalForceMinimum, contactXY=stanceContacts.xy);
        if support.feasible
            farthest = r;
        else
            firstFailure = r;
            if support.withinJointLimits
                limiting.(directions(k).name) = "torque or force distribution";
            else
                limiting.(directions(k).name) = "joint limit";
            end
            break;
        end
    end
    extents.(directions(k).name) = farthest;
    if isnan(firstFailure)
        limiting.(directions(k).name) = "scan maximum";
    end
end
centerSupport = evaluateTachikomaStaticSupport(bodyHeight, rollDeg, pitchDeg, [0.0, 0.0], ...
    skeleton=options.skeleton, torqueLimit=options.torqueLimit, ...
    normalForceMinimum=options.normalForceMinimum, contactXY=stanceContacts.xy);
areaEllipse = pi * 0.5 * (extents.xPlus + extents.xMinus) * 0.5 * (extents.yPlus + extents.yMinus);

region = struct();
region.bodyHeight = bodyHeight;
region.rollDeg = rollDeg;
region.pitchDeg = pitchDeg;
region.centerFeasible = centerSupport.feasible;
region.xPlus = extents.xPlus;
region.xMinus = extents.xMinus;
region.yPlus = extents.yPlus;
region.yMinus = extents.yMinus;
region.approximateArea = areaEllipse;
region.limiting = limiting;
region.centerSupport = centerSupport;
region.stanceContacts = stanceContacts;
region.torqueLimit = centerSupport.torqueLimit;
region.assumption = "flat gait-ready contacts, zero horizontal force inner approximation, continuous torque limit";
end
