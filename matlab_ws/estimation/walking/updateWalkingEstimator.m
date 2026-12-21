function [est, out] = updateWalkingEstimator(est, meas, gaitInfo, dt)
%UPDATEWALKINGESTIMATOR One tick of the walking estimation layer.
%   MEAS carries the estimator-interface sensors: imuAccel/imuGyro (already
%   bias-corrected by the base calibration path or raw), jointPosition (4x3),
%   footNormalForce (4x1). GAITINFO carries the scheduler output needed by
%   the contact fusion: scheduledContact, swingProgress, timeToSwingEnd.
%   OUT exposes the fused estimate consumed by the walking controller:
%   position/velocity/euler, foot world positions, contact probability and
%   binary contact, early/late contact events, and the local terrain plane.

% --- contact fusion --------------------------------------------------------
measCp = struct('footNormalForce', meas.footNormalForce(:));
if isfield(meas, 'footVerticalSpeed')
    measCp.footVerticalSpeed = meas.footVerticalSpeed(:);
end
[est.contactFusion, cpOut] = updateContactProbability(est.contactFusion, measCp, gaitInfo, dt);
est.contactProbability = cpOut.probability;
est.contactBinary = cpOut.contact;
t = est.time;
for leg = 1:4
    if cpOut.earlyContact(leg) && (isempty(est.earlyContactEvents) || ...
            est.earlyContactEvents(end, 2) ~= leg || t - est.earlyContactEvents(end, 1) > 0.1)
        est.earlyContactEvents(end+1, :) = [t, leg]; %#ok<AGROW>
    end
    if cpOut.lateContact(leg) && (isempty(est.lateContactEvents) || ...
            est.lateContactEvents(end, 2) ~= leg || t - est.lateContactEvents(end, 1) > 0.1)
        est.lateContactEvents(end+1, :) = [t, leg]; %#ok<AGROW>
    end
end

% --- legged odometry -------------------------------------------------------
measEkf = struct('imuAccel', meas.imuAccel(:), 'imuGyro', meas.imuGyro(:), ...
    'jointPosition', meas.jointPosition, 'contactProbability', est.contactProbability);
[est.odometer, ekfInfo] = updateWalkingOdometerEKF(est.odometer, measEkf, dt);

% --- terrain plane ---------------------------------------------------------
est.terrainPlane = estimateLocalTerrainPlane(est.odometer.footWorld, est.contactProbability);

est.time = est.time + dt;

out = struct();
out.position = est.odometer.position;
out.velocity = est.odometer.velocity;
out.euler = est.odometer.euler;
out.footWorld = est.odometer.footWorld;
out.contactProbability = est.contactProbability;
out.contact = est.contactBinary;
out.earlyContact = cpOut.earlyContact;
out.lateContact = cpOut.lateContact;
out.terrainPlane = est.terrainPlane;
out.innovationNorm = ekfInfo.innovationNorm;
out.earlyContactEvents = est.earlyContactEvents;
out.lateContactEvents = est.lateContactEvents;
end
