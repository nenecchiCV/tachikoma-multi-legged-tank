function [within, jointPosition, diagnostics] = tachikomaFootIkWithinLimits(footPosition, elbowSign, skeleton)
%TACHIKOMAFOOTIKWITHINLIMITS Check one hip-centered foot position against joint limits.

if nargin < 3 || isempty(skeleton)
    skeleton = tachikomaSkeletonParams();
end
linkLength = skeleton.geometry.thighLength;
jointPosition = legInverseKinematics3D(footPosition, linkLength, elbowSign);
limits = skeleton.joints;
radial = norm(footPosition);

hipRollDeg = rad2deg(jointPosition(1));
hipPitchDeg = rad2deg(jointPosition(2));
kneeInteriorDeg = rad2deg(elbowSign * (jointPosition(2) - jointPosition(3)));
withinRadial = radial >= skeleton.geometry.legRadialMin - 1e-12 && ...
    radial <= skeleton.geometry.legRadialMax + 1e-12;
withinHipRoll = hipRollDeg >= limits.hipRoll.limitDeg(1) - 1e-9 && ...
    hipRollDeg <= limits.hipRoll.limitDeg(2) + 1e-9;
withinHipPitch = hipPitchDeg >= limits.hipPitch.limitDeg(1) - 1e-9 && ...
    hipPitchDeg <= limits.hipPitch.limitDeg(2) + 1e-9;
withinKnee = kneeInteriorDeg >= limits.knee.limitDeg(1) - 1e-9 && ...
    kneeInteriorDeg <= limits.knee.limitDeg(2) + 1e-9;
within = withinRadial && withinHipRoll && withinHipPitch && withinKnee;

diagnostics = struct('radial', radial, 'hipRollDeg', hipRollDeg, ...
    'hipPitchDeg', hipPitchDeg, 'kneeInteriorDeg', kneeInteriorDeg, ...
    'withinRadial', withinRadial, 'withinHipRoll', withinHipRoll, ...
    'withinHipPitch', withinHipPitch, 'withinKnee', withinKnee);
end
